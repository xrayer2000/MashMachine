# MashMachine

An automated homebrewing system developed around a modified Vevor mash tun, an ESP32-based controller and custom temperature regulation.

## Introduction

This project has been a great journey for me to learn even more about the subjects covered in the MPSYS (Systems, Control and Mechatronics) programme at Chalmers University of Technology.

I have specifically applied knowledge from two courses:

- **SSY230 – System Identification**
- **SSY285 – Design of Linear Control Systems**

The mash tun has served as a physical test platform for applying system identification and control theory to a real-world thermal system.

The project is documented below in chronological order, from the first sketches to the final brew day.

## 1. Mash Tun Design and Technical Drawings

![Collage of the first ideas and technical drawings](PicturesAndMovies/images%20and%20movies%20for%20github/1%20-%20Mash%20Tun%20Design%20and%20Technical%20Drawings/collage1.png)

## 2. Initial Heating Prototype with Water Kettle

![Initial heating prototype using a water kettle](PicturesAndMovies/images%20and%20movies%20for%20github/2%20-%20Initial%20Heating%20Prototype%20with%20water%20kettle/water_kettle.png)

## 3. Small Mash Tun Fabrication

The first physical build was a small mash tun made from stainless steel sheet metal. The mechanical work involved milling the bottom plate, welding the vessel and fitting a heating element from a water kettle.

![Collage of the small mash tun fabrication](PicturesAndMovies/images%20and%20movies%20for%20github/3%20-%20Small%20Mash%20Tun%20Fabrication/collage3.svg)

### Welding Videos

https://github.com/user-attachments/assets/f25a4e15-6e44-4505-bbf4-2bfe34d7de5a

https://github.com/user-attachments/assets/1c13a10b-537a-4cbe-8e05-aff711293a5b

https://github.com/user-attachments/assets/ac5284b7-3b2d-48e0-af42-273e9be539e9

## 4. Home Assistant Integration

The system is integrated with Home Assistant for monitoring and interaction.

A local Linux machine acts as a small server, running Home Assistant in a Docker container. The same setup also runs supporting services such as InfluxDB and Grafana.

Communication between the ESP32 and Home Assistant is handled using MQTT.

![Home Assistant dashboard](PicturesAndMovies/images%20and%20movies%20for%20github/4%20-%20Home%20Assistant%20Integration/Home_assistant.jpg)

<img src="PicturesAndMovies/images%20and%20movies%20for%20github/4%20-%20Home%20Assistant%20Integration/Home_assistant_early_stage_phone.svg" alt="Early stage Home Assistant on phone" width="300">

## 5. Heating Element Failure

![Collage of the heating element failure](PicturesAndMovies/images%20and%20movies%20for%20github/5%20-%20Heating%20Element%20Failure/collage5.svg)

## 6. Water-bath Heating System

![Collage of the water-bath heating system](PicturesAndMovies/images%20and%20movies%20for%20github/6%20-%20Water-bath%20Heating%20System/collage6.svg)

## 7. Custom PCB Design for Mash Machine V1 and V2 Small Tun

![Collage of the custom PCB for the small tun](PicturesAndMovies/images%20and%20movies%20for%20github/7%20-%20Custom%20PCB%20Design%20for%20Mash%20Machine%20V1%20and%20V2%20small%20tun/MashTun_small_V2/collage7.svg)

## 8. Original Vevor Mash Tun

The starting point for the larger system was a relatively basic mash tun from Vevor, which only supported simple heating through its original controller.

![Collage of the original Vevor mash tun](PicturesAndMovies/images%20and%20movies%20for%20github/8%20-%20Original%20Vevor%20mash%20tun/collage8.svg)

## 9. Vevor Mash Tun Modification Drawings

I decided to modify the vessel and develop a custom control system to improve temperature regulation and automate the brewing process.

![Collage of the Vevor modification drawings](PicturesAndMovies/images%20and%20movies%20for%20github/9%20-%20Vevor%20Mash%20Tun%20Modification%20drawings/collage9.svg)

## 10. Pump Integration on Vevor

The original controller was removed and replaced with a custom-built ESP32-based control system.

Several hardware modifications were made:

- A circulation system was added using a pump.
- Piping was installed to allow continuous wort circulation.
- The original control electronics were replaced with an ESP32-based system.

The circulation system improves temperature uniformity and makes the system more suitable for model-based control.

![Collage of the pump integration](PicturesAndMovies/images%20and%20movies%20for%20github/10%20-%20Pump%20Integration%20on%20Vevor/collage10.svg)

## 11. CAD and Wooden Frame Construction, Mash Tun and Lauter Tun Reconfiguration

![Collage of the CAD model and wooden frame construction](PicturesAndMovies/images%20and%20movies%20for%20github/11%20-%20CAD%20and%20Wooden%20Frame%20Construction%2C%20Mash%20Tun%20and%20Lauter%20Tun%20Reconfiguration/collage11.svg)

## 12. Water Detection and Safety

![Collage of the water detection sensors](PicturesAndMovies/images%20and%20movies%20for%20github/12%20-%20Water%20Detection%20and%20Safety/collage12.svg)

## 13. Changed Temperature Probe on Vevor from NTC to PT100

The system initially used an NTC thermistor. This approach was eventually abandoned due to calibration difficulties and unreliable measurements.

### NTC Thermistor

The NTC sensor is strongly nonlinear and requires reliable calibration points consisting of temperature and resistance.

In practice, this introduced several problems:

- Calibration was sensitive to measurement noise.
- Small resistance errors could result in significant temperature errors.
- Obtaining consistent and accurate reference temperatures was difficult.

These issues resulted in deviations between measured and actual temperatures.

### PT100

The NTC was replaced with a PT100 resistance temperature detector (RTD).

The main reasons were:

- More linear temperature-resistance characteristics.
- More straightforward calibration.
- Stable and predictable measurements.

This change significantly improved the quality of the temperature measurements, which is particularly important for system identification and state estimation.

![Collage of the NTC to PT100 probe change](PicturesAndMovies/images%20and%20movies%20for%20github/13%20-%20Changed%20temperature%20probe%20on%20Vevor%20NTC%20to%20PT100/collage13.svg)

## 14. Custom PCB Design for Mash Machine V1 and V2 Vevor

![Collage of the custom PCB for the Vevor](PicturesAndMovies/images%20and%20movies%20for%20github/14%20-%20Custom%20PCB%20Design%20for%20Mash%20Machine%20V1%20and%20V2%20VEVOR/collage14.svg)

### PCB Layout

![PCB back layer](PicturesAndMovies/images%20and%20movies%20for%20github/14%20-%20Custom%20PCB%20Design%20for%20Mash%20Machine%20V1%20and%20V2%20VEVOR/MashMachine_Back_Cropped.svg)

![PCB front layer](PicturesAndMovies/images%20and%20movies%20for%20github/14%20-%20Custom%20PCB%20Design%20for%20Mash%20Machine%20V1%20and%20V2%20VEVOR/MashMachine_Front_Cropped.svg)

![MashMachine V2 Vevor PT100 PCB](PicturesAndMovies/images%20and%20movies%20for%20github/14%20-%20Custom%20PCB%20Design%20for%20Mash%20Machine%20V1%20and%20V2%20VEVOR/MashMachine%20-%20V2%20VEVOR%20PT100.svg)

## 15. Requirements Specification

The requirements specification lists the brewing steps that need assistance from the brewer, and the notifications the system gives. The full text is available in [Requirement_spesification.md](PicturesAndMovies/images%20and%20movies%20for%20github/15%20-%20Requirements%20specification/Requirement_spesification.md).

![Requirements specification](PicturesAndMovies/images%20and%20movies%20for%20github/15%20-%20Requirements%20specification/Requirement_spesification.png)

## 16. Brewing Process Alarms with Home Assistant and Grafana Plots

This setup enables:

- Real-time monitoring of temperature, control signals and system states.
- Logging data to InfluxDB for further analysis.
- Visualization of system behaviour in Grafana.
- Remote interaction through the Home Assistant interface.

The integration is useful not only for convenience, but also for collecting experimental data and observing controller performance over time.

Additional functionality includes:

- Hop timers
- Mash programs
- Automated process control
- Home Assistant integration

![Grafana plots of a brew](PicturesAndMovies/images%20and%20movies%20for%20github/16%20-%20Brewing%20Process%20Alarms%20with%20HA%20and%20Grafana%20plots/Grafana.png)

## 17. Final Result

The finished vessel has an insulated exterior to reduce heat losses and improve thermal efficiency.

The original system exhibited temperature overshoot of around 2°C. With the new controller, temperature regulation is significantly improved, with essentially no observable overshoot under normal operating conditions.

![Collage of the final brew day](PicturesAndMovies/images%20and%20movies%20for%20github/17%20-%20Final%20Result/collage17.svg)

## 18. System Identification and Control Design

In the System Identification course, I used the mash tun to collect both estimation and validation data.

Using the System Identification Toolbox in MATLAB, I derived state-space models for three different operating points:

- 50°C
- 65°C
- 75°C

### Estimation and Validation Data

![Estimation and validation data at 50, 65 and 75°C](PicturesAndMovies/images%20and%20movies%20for%20github/System_Identification_for_Modified_VEVOR/50_65_75_degreeds_est_val_data.png)

### 50°C

![System identification at 50°C](PicturesAndMovies/images%20and%20movies%20for%20github/System_Identification_for_Modified_VEVOR/ident_50.png)

### 65°C

![System identification at 65°C](PicturesAndMovies/images%20and%20movies%20for%20github/System_Identification_for_Modified_VEVOR/ident_65.png)

### 75°C

![System identification at 75°C](PicturesAndMovies/images%20and%20movies%20for%20github/System_Identification_for_Modified_VEVOR/ident_75.png)

All system matrices were computed in MATLAB and then implemented directly on the ESP32. The computational work was therefore performed offline rather than on the microcontroller.

### Control System Design

Once the state-space models had been obtained, I used the concepts from Design of Linear Control Systems to design controllers based on the identified models.

I initially implemented a state-feedback LQR controller and later extended it to an LQG controller by adding a Kalman filter for state estimation.

LQG requires an explicit state-space representation of the system dynamics. Unlike conventional PID control, which operates on the control error, LQG uses a model to estimate internal system states and calculate the control input.

However, the LQG controller turned out to be somewhat excessive for this application, since the system exhibits slow and stable thermal dynamics. A well-tuned PID controller would likely have been sufficient.

## System Characteristics

The mash tun exhibits slow dynamics and significant thermal inertia.

Measurements are also affected by noise, making aggressive control unsuitable.

As a result, stability and consistent temperature regulation are more important than fast response.

## Challenges and Lessons Learned

The main difficulty in this project was not the controller design itself.

The most challenging aspects were:

- Obtaining reliable measurement data.
- Constructing a model that accurately represents the real system.
- Handling non-ideal behaviour in a physical system.
- Integrating mechanical, electrical and software components.

The project has provided an opportunity to apply theoretical concepts from system identification and control engineering to a practical application.

## Results

- Modified and insulated stainless-steel mash tun.
- Custom ESP32-based control system.
- Experimental system identification at multiple operating temperatures.
- State-space models derived using MATLAB.
- Implemented LQR and LQG controllers.
- Improved temperature measurement using a PT100.
- Significantly improved temperature regulation.
- Home Assistant, MQTT, InfluxDB and Grafana integration.

## Acknowledgements

A special thanks to my dad for giving me the opportunity to carry out the welding work at his workplace, **MTA Sahlgrenska**. His help made the fabrication of the stainless-steel mash tun possible, and I really appreciate his support throughout the project.
