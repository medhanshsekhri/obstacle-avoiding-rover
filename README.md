# Obstacle-Avoiding Rover

A four-wheel Arduino rover that finds its own way with a single ultrasonic sensor. It drives straight until something is in the way, looks right and left, and takes the side with more room.

Final tests, all on this version (v9.7): 5 out of 5 runs worked in each of four setups: a hallway and back, a box on the left, a box on the right, and a surprise box put down mid-run.

## How it works

1. Drive straight until something is 50 cm away.
2. Stop, look right, look left, and pick the side with more room.
3. Spin that way until the walls are out of the sensor's view.
4. Check both front corners. If a wall is across one, turn until it is out of the way.
5. Drive on, glancing to the sides when nothing is showing ahead, and steer only if a wall is close.

## Parts

- Arduino UNO R3
- 4WD chassis with four geared DC motors
- 2 × L298N motor drivers, one per side
- HC-SR04 ultrasonic sensor on an SG90 servo
- 3S LiPo (11.1 V, 2200 mAh)

About 25 × 15 × 10 cm, 805 g with both batteries.

## Pins

| Part | Arduino pins |
| --- | --- |
| Back-left motor | 8, 9 |
| Front-left motor | 2, 3 |
| Front-right motor | 4, 7 |
| Back-right motor | 10, 11 |
| Left driver enable (speed) | 5 |
| Right driver enable (speed) | 6 |
| Sensor trigger, echo | 12, 13 |
| Servo signal | A0 |
| Random seed, leave unconnected | A1 |

## Run it

1. Open `rover_v9_7/rover_v9_7.ino` in the Arduino IDE. It only needs the `Servo` library.
2. Upload it to an Arduino UNO with the wheels off the ground for the first run.
3. The distances, speeds and turn settings to tune are at the top of the file.

The motors shut off after 60 seconds, or if the rover stays stuck. Press reset to run again.

## Known limits

- It needs clear space on the open side. In an earlier, tighter box layout, this code backed up and spun instead of turning cleanly.
- It can miss thin objects or clip them with a corner, because there is one sensor in the middle.
- It has no map, so it does not find its way back to its old path.

## Credit

The code was co-made with Claude, Anthropic's AI model. Build, wiring, testing and design decisions by Medhansh Sekhri.
