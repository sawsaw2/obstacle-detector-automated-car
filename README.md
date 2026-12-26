# Obstacle-Avoiding Car

An Arduino car that drives by itself and avoids obstacles. An ultrasonic sensor on a servo watches the road ahead. When something is closer than 15 cm, the car stops, backs up, looks right and left, and turns to the side with more space.

## Hardware

- Arduino Uno
- Adafruit Motor Shield v1 (AFMotor) with 4 DC motors
- HC-SR04 ultrasonic sensor
- Servo motor
- Battery pack, chassis, jumper wires

| Part | Connection |
| --- | --- |
| HC-SR04 Trig | A0 |
| HC-SR04 Echo | A1 |
| Servo signal | Pin 10 |
| Motors 1 to 4 | Motor shield M1 to M4 |

## Setup

1. Install the **Adafruit Motor Shield library** (v1), **NewPing** and **Servo** in the Arduino IDE Library Manager.
2. Open `obstacle_avoiding_car/obstacle_avoiding_car.ino`.
3. Select Arduino Uno and upload.
4. Put the car on the floor in an open area and switch it on.

The constants at the top of the sketch set the obstacle distance, speeds and servo angles.
