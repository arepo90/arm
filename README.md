# Automated Grip Assistance System: a tendon-driven prosthetic hand

| Folder | Appendix | Content |
| --- | --- | --- |
| [`firmware/`](firmware) | A | Bare-metal C for the Teensy 4.1 (drivers, control library, voice pipeline), host tests |
| [`test-data/`](test-data) | B | Raw logs of the tests in Section 8, and the scripts that make the report's figures |
| [`cad/`](cad) | C | Hand and forearm assembly (STEP, SLDASM) |
| [`electronics/`](electronics) | D | Schematic, PCB layout and Gerber files |
| [`voice-model/`](voice-model) | E | Training and quantisation scripts, test-set results |
| [`phone-app/`](https://github.com/arepo90/arm-interface) | F | Companion web app: the [arm-interface](https://github.com/arepo90/arm-interface) repository, linked as a submodule |

```bash
git clone --recurse-submodules https://github.com/arepo90/arm.git
```
