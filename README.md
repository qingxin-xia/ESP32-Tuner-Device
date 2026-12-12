# ESP32-Tuner-Device
An ESP32 tuner that measures accuracy of a target note and utilizes FFT for real-time note detection

## Key Features:
* Uses state machine to switch between selecting a target note with a potentiometer, reading the accuracy of a target note, and detecting notes in real-time
* Meant to be a fun project for others to practice 


## Materials List:
* ESP32 Microcontroller
* microphone module
* 0.96in OLED display 
* potentiometer
* 2 push buttons
* Jump wires and breadboard OR soldering materials

<p align="center">
  <img src="./assets/prototypeSetup.JPG" alt="Setup" style="margin-top: 50px;"/>
</p>

## How to Use:
* In the Arduino IDE, download the relevant Adafruit graphics libraries listed at the top of the code
* Wire the components according to 3.3V, ground, and the pin numbers listed at the top of the code (additional wiring schematic for ease will be added soon)
* Upload code onto the microcontroller
* Confirm target note selection with button 2
* Switch to general note detection with button 1
* Full state machine description are in code comments

## Accuracy
* The pitch detection from around 117 Hz to 4000 Hz is fairly accurate
* Below is a plot of the measured and target frequency in response to a logarithmic frequency sweep from 15 Hz to 4.2 kHz with a period of 100 seconds as well as the accuracy of a single note, D6:


<p align="center">
  <img src="./assets/frequencyAccuracy.png" alt="Demo Animation" style="margin-top: 50px;"/>
</p>
<p align="center">
  <img src="./assets/D6Accuracy.png" alt="Demo Animation" style="margin-top: 50px;"/>
</p>