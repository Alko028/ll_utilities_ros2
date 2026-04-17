from gpiozero import PWMOutputDevice

PWM_LEVEL = 1


class LazyPWMOutputDevice:
    def __init__(self, gpio_pin):
        self.gpio_pin = int(gpio_pin)
        self._device = None

    def _ensure_device(self):
        if self._device is None:
            self._device = PWMOutputDevice(self.gpio_pin)
        return self._device

    @property
    def value(self):
        if self._device is None:
            return 0.0
        return self._device.value

    @value.setter
    def value(self, new_value):
        self._ensure_device().value = new_value

    def set_if_initialized(self, new_value):
        if self._device is not None:
            self._device.value = new_value

    def close(self):
        if self._device is not None:
            self._device.close()
            self._device = None


PWM_A = LazyPWMOutputDevice(12)
PWM_B = LazyPWMOutputDevice(13)
PWM_C = LazyPWMOutputDevice(18)
PWM_D = LazyPWMOutputDevice(19)
PWM_E = LazyPWMOutputDevice(6)
PWM_F = LazyPWMOutputDevice(16)
PWM_G = LazyPWMOutputDevice(20)
PWM_H = LazyPWMOutputDevice(21)


def stop_all_pwm():
    PWM_A.set_if_initialized(0)
    PWM_B.set_if_initialized(0)
    PWM_C.set_if_initialized(0)
    PWM_D.set_if_initialized(0)
    PWM_E.set_if_initialized(0)
    PWM_F.set_if_initialized(0)
    PWM_G.set_if_initialized(0)
    PWM_H.set_if_initialized(0)
