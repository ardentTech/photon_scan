# Photon Scan
This project is the result of my initial foray into the STM32, C and FreeRTOS worlds. It is an ongoing effort to
implement the "brains" behind a smart solar tracking system, albeit (currently) without the associated solar power
generation system.

![Architecture](/assets/software_arch.png)

## Hardware
- [STM32 Nucleo-F767ZI](https://www.digikey.com/en/products/detail/stmicroelectronics/NUCLEO-F767ZI/6004740?s=N4IgTCBcDaIHIFcDGAbApgewLQDEDsAbHgFoCSIAugL5A)
- [Pan-Tilt kit](https://www.adafruit.com/product/1967)
- [5516 LDR](https://www.adafruit.com/product/161) (x4)
- [PEC11 Rotary Encoder](https://www.adafruit.com/product/377) (x2)
- Servo power supply: 5V, 1.0A
- SPDT switch (x1)
- Breadboard
- Jumper cables

## System Overview

### Servos
- The two Tower SG90 servos of the pan-tilt mechanism rely on two TIM3 channels for a consistent 50Hz PWM signal.
- The duty cycles of the PWM signals are manipulated to precisely position the servos within their respective ranges of travel.
- The servos can follow a multistep sequence to traverse the full range of their available travel.
- The servo sequence is managed by a simple state machine and a static array of predefined movements.
- At each step of the sequence, the four ADC channels are sampled.
- Per sequence, the min and max ADC values are determined as well as the respective servo positions.

### LDR Quad ###
- Four channels of ADC1 are used to read voltages from the 5516 LDRs and then write the values into a circular buffer on DMA2.
- A custom bracket for the four 5516 LDRs was designed and 3d-printed to fit into the top of the pan-tilt mechanism.

### User Inputs ###
- A user can press the on-board blue button to start a new servo sequence or cancel a running one.

### Logging ###
Logging is implemented over UART3.

## History
This project was my first foray into the STM32 world, and started with a [Nucleo-C031C6](https://www.digikey.com/en/products/detail/stmicroelectronics/NUCLEO-C031C6/17083790)
board and the CubeMX and CubeIDE applications. The 32 Kb flash module quickly become a limiting factor, so I replaced it
with a [Nucleo-F767ZI](https://www.digikey.com/en/products/detail/stmicroelectronics/NUCLEO-F767ZI/6004740?s=N4IgTCBcDaIHIFcDGAbApgewLQDEDsAbHgFoCSIAugL5A)
that I was also using to work through [Hands-On RTOS with Microcontrollers](https://www.packtpub.com/en-us/product/hands-on-rtos-with-microcontrollers-9781803243047).
Once the core functionality was implemented with a superloop, I integrated FreeRTOS and refactored as necessary. 

Once the implementation was validated within CubeIDE, I ported the project to CLion since it's a more modern IDE
(and I'm familiar with IntelliJ products). Once that was complete, I ramped up on CMake and Unity and further refactored
the codebase to integrate the two.

The current project structure has made ongoing development much more enjoyable and efficient while lowering the barrier
to entry for identifying regressions and improving test coverage. Most importantly, this effort has eased the process of
adding and/or modifying features by providing a sane baseline.

### TODO
- [x] utils lib + unit tests
- [x] README
- [x] comments
- [ ] record a video
- [ ] const args
- [ ] is MPU needed?
- [ ] diagrams (context, block, organigram and layering)
- [x] move servos to min/max at sequence end
- [ ] integrate rotary encoders
- [ ] manual + auto modes
- [x] servo easing
- [ ] real-time tracking
- [ ] further improve rotary encoder bounce handling
- [ ] solar power generation system