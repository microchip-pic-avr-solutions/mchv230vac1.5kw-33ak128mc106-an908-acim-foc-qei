# mchv230vac1.5kw-33ak128mc106-an908-acim-foc-qei v1.0.0
### Release Highlights
This is the first version of code for sensored field oriented control of ACIM with Incremental Encoder on MCHV-230VAC-1.5KW Development Board [(EV78U65A)](https://www.microchip.com/en-us/development-tool/ev78u65a) with dsPIC33AK128MC106 MC DIM [(EV68M17A)](https://www.microchip.com/en-us/development-tool/ev68m17a). 

The code is set up for running a LEESON 3-Phase Induction Motor (230V, 60Hz, 1/3HP, 1.4A) mounted with a Phoenix America H9 Series Incremental Magnetic Encoder (H9-0512-0500-05-A-Y-A-F-A-X). The motor is tested under no load conditions. To achieve optimal performance under loaded conditions, the control parameters in the firmware may need additional tuning.

### Features Added\Updated
- Code flow is managed by State Machines to allow seamless integration of load-specific algorithms and application-specific communication interfaces
- Integrates two variants of flux weakening,
    1. Voltage Feedback Method (PI controller-based magnetizing current generation to maintain operation within the voltage limit circle)
    2. Inverse Speed Method (Computes magnetizing current based on inverse relation to speed reference)
- Supports sensorless operartion using Back EMF-based PLL estimator
- DC bus voltage compensation
- Over Current Fault
	1. Software limit on the phase current
	2. DC Bus current protection using dsPIC? features such as PWM PCI, comparator and DAC


