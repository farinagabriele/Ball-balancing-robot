# Ball Balancing Robot

This repository contains the code and documentation for a **Ball Balancing Robot** project. The goal is to create a robot that can automatically balance a ball on a flat plate using two servomotors and feedback from a touchscreen interface, with Arduino as the controller.

## Project Overview

Inspired by [this ball balancing project](https://www.bedelstein.com/balanceball), our design uses:

- **2 Servomotors** for controlling the tilt of the plate in two axes (X and Y).
- **1 Touchscreen** to detect the position of the ball on the plate.
- **Arduino** to process the sensor input and control the servomotors.

By constantly adjusting the plate angle based on the ball’s detected position, the system aims to keep the ball centered.

## Components

- **Arduino Board**
- **2 x Servo Motors**
- **Touchscreen Sensor** (compatible with Arduino)
- **Ball and Plate Assembly**
- **Power Supply**

## How It Works

1. The touchscreen detects the position of the ball.
2. Arduino receives the positional data and runs a feedback control algorithm.
3. Based on the ball's position, Arduino calculates necessary adjustments and sends commands to the servomotors.
4. The servomotors tilt the plate, trying to move the ball to the center.

## Getting Started

### Prerequisites

- [Arduino IDE](https://www.arduino.cc/en/Main/Software)
- Basic electronic components (see above)
- Servo and touchscreen libraries (may be required for your specific hardware)

### Setup

1. Assemble the plate and mount the ball.
2. Connect servos and touchscreen to Arduino as per your hardware configuration.
3. Upload the code from this repository using Arduino IDE.

## Usage

- Power the Arduino and place the ball on the plate.
- Observe as the robot automatically balances the ball by adjusting the plate.

## References

- Original inspiration and guide: [ball balancing robot by Ben Edelstein](https://www.bedelstein.com/balanceball)

## License

This project is for educational and hobby purposes. See [LICENSE](LICENSE) for details.

## Contributing

Pull requests and suggestions are welcome!

---

**Enjoy building your Ball Balancing Robot!**