#include <memory>

#include <QAbstractSpinBox>
#include <QApplication>
#include <QComboBox>
#include <QEvent>
#include <QFocusEvent>
#include <QKeyEvent>
#include <QLineEdit>
#include <QObject>
#include <QPlainTextEdit>
#include <QQmlContext>
#include <QSet>
#include <QTextEdit>
#include <QTimer>
#include <QWidget>

#include <gz/gui/Plugin.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/twist.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/transport/Node.hh>

class TankKeyboard final : public gz::gui::Plugin
{
  Q_OBJECT
  Q_PROPERTY(bool armed READ Armed NOTIFY StateChanged)

  public: TankKeyboard()
  {
    this->title = "Tank Keyboard";
    this->publisher = this->node.Advertise<gz::msgs::Twist>("/tank/keyboard_cmd");
    this->brakePublisher =
        this->node.Advertise<gz::msgs::Boolean>("/tank/keyboard_brake");
    this->timer.setInterval(50);
    QObject::connect(&this->timer, &QTimer::timeout, this, [this]()
    {
      this->PublishCommand();
    });
    if (qApp)
      qApp->installEventFilter(this);
  }

  public: ~TankKeyboard() override
  {
    if (qApp)
      qApp->removeEventFilter(this);
    this->Disarm();
  }

  public: bool Armed() const
  {
    return this->armed;
  }

  protected: void LoadConfig(const tinyxml2::XMLElement *) override
  {
    if (this->Context())
      this->Context()->setContextProperty("TankKeyboard", this);
  }

  public slots: void SetArmed(bool _armed)
  {
    if (_armed == this->armed)
      return;
    this->armed = _armed;
    this->heldKeys.clear();
    if (this->armed)
    {
      this->timer.start();
      emit this->StateChanged();
      this->PublishCommand();
    }
    else
    {
      this->timer.stop();
      this->PublishBrake(false);
      this->PublishZero();
      emit this->StateChanged();
    }
  }

  public slots: void ToggleArmed()
  {
    this->SetArmed(!this->armed);
  }

  signals: void StateChanged();

  protected: bool eventFilter(QObject *_watched, QEvent *_event) override
  {
    if (_event->type() == QEvent::ApplicationDeactivate ||
        _event->type() == QEvent::WindowDeactivate)
    {
      this->SetArmed(false);
      return false;
    }

    if (this->armed && _event->type() == QEvent::FocusIn &&
        this->FocusIsTextInput(_watched))
      this->SetArmed(false);

    if (this->armed && _event->type() == QEvent::ShortcutOverride)
    {
      auto *shortcut = static_cast<QKeyEvent *>(_event);
      if (this->IsControlKey(shortcut->key()) && !this->FocusIsTextInput(_watched))
      {
        shortcut->accept();
        return true;
      }
    }

    if (!this->armed || (_event->type() != QEvent::KeyPress &&
                         _event->type() != QEvent::KeyRelease))
      return QObject::eventFilter(_watched, _event);

    auto *keyEvent = static_cast<QKeyEvent *>(_event);
    const int key = keyEvent->key();
    if (!this->IsControlKey(key))
      return QObject::eventFilter(_watched, _event);

    if (this->FocusIsTextInput(_watched))
    {
      this->SetArmed(false);
      return false;
    }

    if (_event->type() == QEvent::KeyPress)
    {
      if (!keyEvent->isAutoRepeat())
      {
        if (key == Qt::Key_Space)
        {
          this->heldKeys.clear();
          this->heldKeys.insert(key);
          this->PublishCommand();
        }
        else if (!this->heldKeys.contains(Qt::Key_Space))
        {
          this->heldKeys.insert(key);
        }
      }
    }
    else if (!keyEvent->isAutoRepeat())
    {
      this->heldKeys.remove(key);
    }
    return true;
  }

  private: static bool IsControlKey(int _key)
  {
    return _key == Qt::Key_W || _key == Qt::Key_A || _key == Qt::Key_S ||
           _key == Qt::Key_D || _key == Qt::Key_Space;
  }

  private: bool FocusIsTextInput(QObject *_watched) const
  {
    auto isTextInput = [](QObject *focus)
    {
      for (QObject *object = focus; object; object = object->parent())
      {
        if (qobject_cast<QLineEdit *>(object) ||
            qobject_cast<QTextEdit *>(object) ||
            qobject_cast<QPlainTextEdit *>(object) ||
            qobject_cast<QAbstractSpinBox *>(object))
          return true;
        auto *combo = qobject_cast<QComboBox *>(object);
        if (combo && combo->isEditable())
          return true;
        if (object->inherits("QQuickTextInput") || object->inherits("QQuickTextEdit"))
          return true;
      }
      return false;
    };
    return isTextInput(_watched) || isTextInput(QApplication::focusObject());
  }

  private: void PublishCommand()
  {
    if (!this->armed)
      return;
    this->PublishBrake(this->heldKeys.contains(Qt::Key_Space));
    double linear = 0.0;
    double angular = 0.0;
    if (!this->heldKeys.contains(Qt::Key_Space))
    {
      if (this->heldKeys.contains(Qt::Key_W)) linear += 2.0;
      if (this->heldKeys.contains(Qt::Key_S)) linear -= 2.0;
      if (this->heldKeys.contains(Qt::Key_A)) angular += 0.55;
      if (this->heldKeys.contains(Qt::Key_D)) angular -= 0.55;
    }

    gz::msgs::Twist command;
    command.mutable_linear()->set_x(linear);
    command.mutable_angular()->set_z(angular);
    if (this->publisher)
      this->publisher.Publish(command);
  }

  private: void PublishBrake(bool _braking)
  {
    if (!this->brakePublisher)
      return;
    gz::msgs::Boolean brake;
    brake.set_data(_braking);
    this->brakePublisher.Publish(brake);
  }

  private: void PublishZero()
  {
    if (!this->publisher)
      return;
    gz::msgs::Twist zero;
    this->publisher.Publish(zero);
  }

  private: void Disarm()
  {
    if (!this->armed)
      return;
    this->SetArmed(false);
  }

  private: bool armed{false};
  private: QSet<int> heldKeys;
  private: QTimer timer;
  private: gz::transport::Node node;
  private: gz::transport::Node::Publisher publisher;
  private: gz::transport::Node::Publisher brakePublisher;
};

GZ_ADD_PLUGIN(TankKeyboard, gz::gui::Plugin)
GZ_ADD_PLUGIN_ALIAS(TankKeyboard, "Tank Keyboard")

#include "TankKeyboard.moc"
