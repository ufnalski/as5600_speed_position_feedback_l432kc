# AS5600 absolute encoder feedback control loop demo using Stabilus POWERISE actuator [STM32L432KC]
The introductory story is told [here](https://github.com/ufnalski/audi_a7_stabilus_powerise_l432kc). The actuator comes with a quadrature encoder. An absolute encoder is added to make it more versatile didactic aid. Affordability of DIY projects is our priority, therefore AS5600 is selected - a popular choice among DIY-ers. We are going to close a speed control loop. A simplified control structure without a current/torque control loop will be used. A proportional-integral controller is to be deployed. [Here](https://github.com/ufnalski/one_dof_copter_bno055_l432kc) you can get familiar with the relevant practicalities such as anti-windup and discretization. Your task will be to add outer position control loop. If constant references are to be tracked and constant disturbances are to be rejected it is sufficient to deploy the proportional controller, assuming that the speed controller contains the integral part. Why? Apply the [internal model principle](https://www.mathworks.com/matlabcentral/fileexchange/75208-internal-model-principle) to demonstrate that. Have fun with feedback control systems!

![AS5600 absolute encoder in action](/Assets/Images/as5600_powerise_in_action.jpg)
![AS5600 absolute encoder drive response](/Assets/Images/serial_plotter_speed_response.JPG)
![AS5600 absolute encoder rubber bound](/Assets/Images/as5600_board_rubber_bound.jpg)
![AS5600 absolute encoder integration](/Assets/Images/as5600_powerise_integration.jpg)
![AS5600 absolute encoder display](/Assets/Images/drive_speed_incremental_encoder.jpg)
![AS5600 absolute encoder drive converter](/Assets/Images/h_bridge_converter_battery_indicator.jpg)

> [!IMPORTANT]
> This is not a precision drive - the planetary gear has a noticeable backlash (it's a 10-year-old used part), the magnet alignment is not great (notice my "very" rapid prototyping approach with rubber bands), and the whole assembly is not vary stiff (the magnet is not even glued to the shaft). On the positive side, such a setup let's you observe how the magnet misalignment (incl. eccentricity) affects the sensor operation. Building physical drives gives you additional insights into phenomena related to their operation - phenomena we simplify or even completely neglect when playing with basic numerical simulation models.

> [!TIP]
> Not happy with the speed ripples you get even though everything seems to be sound mechanically? Maybe the resolution of your encoder is too low. You may also experiment with low-pass filtering of measured speed. The two firsthand choices are increasing the sampling period (averaging is low-pass filtering) or adding a first-order lag element (repurpose the one on in the code of pulse timing for the incremental encoder - now it's there just for HMI purposes and that is why it has such a big time constant set). You should also check your encoder - some devices offer edge computing in the form of configurable filters. Be aware that such filtering always comes at a cost - notice that you have to slow down the transients to keep similar overshoot. Lowering the frequency bandwidth of the measurement system helps tackle noise but at the same times distorts information about the plant state by introducing a phase shift (a delay) and an amplitude attenuation. We are going to improve the drive response during the classes.

# Libraries, datasheets, and tools
* [ams AS5600 Position Sensor](https://ams-osram.com/products/sensor-solutions/position-sensors/ams-as5600-position-sensor) (ams OSRAM)
* [AMS AS5600 Driver](https://github.com/raulgotor/ams_as5600) (Raul Gotor, raulgotor) [MIT license]
* [stm32-ssd1306 OLED driver](https://github.com/afiskon/stm32-ssd1306) (Aleksander Alekseev, afiskon) [MIT license]
* [Serial plotters](https://github.com/ufnalski/uart_to_arduino_plotter_g431kb) (a bunch of serial plotters I've played with)
* [web-serial-plotter](https://sekigon-gonnoc.github.io/web-serial-plotter/) (sekigon-gonnoc) [MIT license]

# Exemplary hardware
* [Audi A7 Stabilus POWERISE actuator](https://allegro.pl/listing?string=4G8827852F&order=p)
* [AS5600 magnetic encoder](https://sklep.msalamon.pl/produkt/as5600-enkoder-magnetyczny-12-bit/)
* [BTS7960B H-bridge converter](https://sklep.msalamon.pl/produkt/sterownik-silnika-dc-bts7960b-mostek-h-max-43a/)
* [SoC indicator](https://sklep.msalamon.pl/produkt/wskaznik-naladowania-akumulatora-li-ion-1-8s-zielony/)
* [Gens ace G-Tech 5500mAh 11.1V 3S1P 60C HardCase](https://avifly.pl/en/3s-lipo-batteries/akumulator-gens-ace-g-tech-5500mah-111v-3s1p-60c-hardcase)
* [ams AS5600_SO_REF_RB Reference design board](https://ams-osram.com/products/boards-kits-accessories/boards/ams-as5600-so-ref-rb-reference-design-board) (ams OSRAM) [convenient if you plan to develop an encoder knob]

# Missing files?
Don't worry :slightly_smiling_face: Just log in to MyST and hit Alt-K to generate /Drivers/CMCIS/ and /Drivers/STM32L4xx_HAL_Driver/ based on the .ioc file. After a couple of seconds your project will be ready for building.

# What next?
Build a fully-blown control system with an inner current/torque control loop. A selection of Hall-effect current sensors can be found [here](https://www.pololu.com/category/118/current-sensors).

# Call to action
Create your own [home laboratory/workshop/garage](http://ufnalski.edu.pl/control_engineering_for_hobbyists/2025_dzien_popularyzacji_matematyki/Dzien_Popularyzacji_Matematyki_2025.pdf)! Get inspired by [ControllersTech](https://www.youtube.com/@ControllersTech), [DroneBot Workshop](https://www.youtube.com/@Dronebotworkshop), [Andreas Spiess](https://www.youtube.com/@AndreasSpiess), [GreatScott!](https://www.youtube.com/@greatscottlab), [bitluni's lab](https://www.youtube.com/@bitluni), [ElectroBOOM](https://www.youtube.com/@ElectroBOOM), [Phil's Lab](https://www.youtube.com/@PhilsLab), [atomic14](https://www.youtube.com/@atomic14), [That Project](https://www.youtube.com/@ThatProject), [Paul McWhorter](https://www.youtube.com/@paulmcwhorter), [Max Imagination](https://www.youtube.com/@MaxImagination), [Nikodem Bartnik](https://www.youtube.com/@nikodembartnik), [Stuff Made Here](https://www.youtube.com/@StuffMadeHere), [Mario's Ideas](https://www.youtube.com/@marios_ideas), [Aaed Musa](https://www.aaedmusa.com/), [Haase Industries](https://www.youtube.com/@h1tec), and many other professional hobbyists sharing their awesome projects and tutorials! Shout-out/kudos to all of them! Promote [README-driven learning](http://ufnalski.edu.pl/proceedings/sene2025/Ufnalski_PE_formatted_SENE_2025.pdf) :sunglasses:

> [!WARNING]
> Electric drives and feedback control systems - do try them at home :grey_exclamation:

220+ challenges to start from: [Control Engineering for Hobbyists at the Warsaw University of Technology](http://ufnalski.edu.pl/control_engineering_for_hobbyists/Control_Engineering_for_Hobbyists_list_of_challenges.pdf).

Stay tuned!
