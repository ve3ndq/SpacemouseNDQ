# SpacemouseNDQ

SpacemouseNDQ is an open source project that aims to turn an Arduino Pro Micro into a 6‑degree-of-freedom input device. The firmware reads sensor data for translation and rotation along three axes each and exposes the values as a USB HID joystick so that it can be used for 3D navigation in CAD or modeling applications.

## Features

- Uses the USB HID capabilities of the Pro Micro.
- Translates six analog input channels to X/Y/Z translation and rotation values.
- Sends HID reports at a default rate of 100 Hz for smooth control.
- Designed to be easily extended with buttons or alternate sensors.

## Repository Layout

This repository is still in its early stages. The following directories are expected:

- `src/` – Arduino firmware files.
- `hardware/` – reference wiring diagrams and CAD models.

Currently only this README is present while the initial code is prepared.

## Getting Started

1. Install the [Arduino IDE](https://www.arduino.cc/en/software) and add support for the Pro Micro board.
2. Clone this repository and open the sketch found in `src/` (to be added).
3. Wire your sensors according to the diagrams in `hardware/`.
4. Compile and upload the sketch. The board will enumerate as a joystick device which can be tested in any application that supports HID input.

## License

This project is licensed under the MIT License. See [LICENSE](LICENSE) for details.

## Contributing

Pull requests are welcome as the project evolves. Bug reports and feature requests can be opened as issues on the repository.
