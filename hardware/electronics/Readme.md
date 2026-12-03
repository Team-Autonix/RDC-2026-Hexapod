## 🔌 I2C Bus Architecture

```text
I2C Bus 1
├── I2C Multiplexer         # Addresses multiple Time-of-Flight (ToF) sensors without address collisions
└── Time-of-Flight Sensors  # Distance / obstacle detection routed through multiplexer channels

I2C Bus 2
├── OLED Display            # Status, telemetry, or debug readout
├── Servo Driver            # PWM servo control (e.g., PCA9685)
└── Color Sensor (Bottom)   # Downward-target color detection

I2C Bus 3
├── Gyroscope Module        # Orientation / angular rate / balance feedback
└── Color Sensor (Top)      # Forward-facing color detection
