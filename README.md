 Autonomous Robot Car with ESP8266 & YOLOv8

This project is an autonomous robot car capable of real-time object detection and tracking using YOLOv8.  
It is controlled by a Python application (the "Brain") and an ESP8266 microcontroller (the "Body") for navigation.

---

Repository Structure
- **python/**
  - `app.py`: Main Python script with YOLOv8 detection loop, Tkinter GUI, and HTTP command logic.
  - `requirements.txt`: Python libraries required for the project.
- **esp8266/**
  - `robot_car.ino`: Arduino code for the ESP8266 (motors, HC-SR04, HTTP server).
- **assets/**
  - Demo video (`demo.mp4`) and screenshots.

---

 How to Set Up the Project

### Step 1: Clone the Repository
```bash
git clone https://github.com/<AMo48-lang>/robot-autonome-esp8266.git
cd robot-autonome-esp8266
Step 2: Set up the ESP8266 (The Robot’s Body)
Install the Arduino IDE.

Install ESP8266 Board support:

File > Preferences > add:
http://arduino.esp8266.com/stable/package_esp8266com_index.json

Tools > Board > Board Manager > install “esp8266”.

Flash the code:

Open esp8266/robot_car/robot_car.ino in Arduino IDE.

Set your Wi-Fi ssid and password.

Upload to the ESP8266.

Step 3: Set up the Python Application (The Brain)
bash
Copier
Modifier
cd python/
pip install -r requirements.txt
python app.py
Step 4: Configuration
Camera IP: update CAMERA_ID in app.py.

ESP8266 IP: update ESP8266_IP (shown in Serial Monitor after boot).

Demo
See assets/demo.mp4.