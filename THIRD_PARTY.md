# Third-party work

| What | Origin | Terms | In this repository? |
|---|---|---|---|
| Hack architecture, Hack assembly, VM language | *Nand to Tetris*, N. Nisan and S. Schocken, nand2tetris.org | course materials: [CC BY-NC-SA 3.0](https://www.nand2tetris.org/license); the authors ask not to publish project solutions | no course files, and no files that correspond to course exercises: see [docs/COURSE_PARTS.md](docs/COURSE_PARTS.md). The compiler `motionc` is for a different language, written for this project; it produces code for the VM of the course |
| ESP-IDF 6.1 | Espressif | Apache-2.0 | no; needed to build the firmware |
| BMI160 registers | Bosch data sheet | facts from a data sheet | own driver |
| SSD1312 start-up values | Solomon Systech data sheet; one value compared with the u8g2 project (BSD-2-Clause) | facts | own driver, no u8g2 code |
| Pin numbers of the EGo1 board | manual of the maker | facts | own constraints files |
| NumPy, OpenCV, SciPy, Matplotlib, Pillow | their projects | BSD, Apache-2.0, PSF-type, MIT-CMU | no; installed with pip |
| Vivado 2026.1 | AMD | proprietary, free edition | no; build reports of the own design are included |
| Boards and modules | E-Elements, DFRobot, others | products | no manuals, no vendor files |

Names of products and companies belong to their owners. This project is not connected to them.
