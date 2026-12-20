# Line Follower Robot (Arduino Nano, TB6612FNG, PID)

An autonomous line-following robot built solo for the **Expelliarmus 2024-2025** national-level technical event at Kongu Engineering College (Robotics Club of KEC), 11 March 2025.

> **Note:** this is a re-created version of the program. The original competition code was lost, so `line_follower.ino` is rebuilt from the same hardware and logic. Check the wiring and tune the gains on your own robot.

## Hardware

- Arduino Nano
- TB6612FNG dual motor driver
- Digital IR sensor array (sensors 1 to 5, left to right)
- 2 DC motors with wheels, motor battery

## Wiring

**Arduino Nano to TB6612FNG**

| Nano | TB6612FNG | Function |
|------|-----------|----------|
| D7 | AIN1 | Left motor direction |
| D8 | AIN2 | Left motor direction |
| D5 (PWM) | PWMA | Left motor speed |
| D9 | BIN1 | Right motor direction |
| D10 | BIN2 | Right motor direction |
| D6 (PWM) | PWMB | Right motor speed |
| D4 | STBY | Driver enable (HIGH = on) |
| 5V | VCC | Logic supply |
| GND | GND | Common ground with the motor battery |
| Battery + | VM | Motor supply |

Left motor connects to AO1/AO2 and right motor to BO1/BO2. If a motor spins the wrong way, swap its two wires.

**IR sensors**

| Nano | Sensor |
|------|--------|
| A0 | IR sensor 1 (far left) |
| A1 | IR sensor 2 |
| A2 | IR sensor 3 (centre) |
| A3 | IR sensor 4 |
| A4 | IR sensor 5 (far right) |

Power the sensors from 5V and GND.

## How it works

1. Read the five digital IR sensors (a black line is HIGH on most modules; change `BLACK_LEVEL` if yours is the other way round).
2. **No black line detected** -> stop the motors.
3. **All sensors on black** -> stop the motors.
4. Otherwise compute the line position as the average of the weights `-2, -1, 0, 1, 2` of the sensors on black, and run a PID controller on it.
5. Steer by speeding up one motor and slowing the other: `left = BASE_SPEED + correction`, `right = BASE_SPEED - correction`.

Motion resumes by itself as soon as a valid line is seen again.

## Tuning

Edit these values at the top of `line_follower.ino`:

- `BASE_SPEED` and `MAX_SPEED` (0-255)
- `Kp`, `Ki`, `Kd`: raise `Kp` until the robot follows the line, add `Kd` to remove wobble, keep `Ki` at 0 unless the robot drifts.

Set `DEBUG = true` to print the sensor states (`1` = black) at 115200 baud.

## Upload

Open `line_follower.ino` in the Arduino IDE, select **Arduino Nano** and the right processor, then upload.

## Author

P Hareesh Kumar, B.E. Mechatronics, HICET, Coimbatore. Portfolio: https://7hareesh7.github.io
