# Legacy Omniphone — MPR121 ELE9/ELE10 PWM bug

Keep the working 11 sensor/LED pairs across two boards. Revisit this optional test when finishing the legacy custom series. No bench results yet for independent PWM with both DAT bits high.

## What we know

- [NXP technical support, 2013](https://community.nxp.com/t5/Sensors/Using-PWM-on-GPIO-on-MPR121/m-p/239726) confirmed a PWM5 logic bug and recommended setting DAT bits 5 and 6 high together or moving the LED to ELE11. The report concerns GPIO5 (ELE9). It doesn't establish that the pins are electrically linked or that both PWM duty values must match.
- On this instrument, ELE10 (GPIO6) worked with ELE9 mirrored. [config.h](config.h) documents the relocated LEDs and unused ELE9 outputs. [main.cpp](main.cpp) copies brightness from GPIO6 to GPIO5 on each board. [setLEDs8](../../lib/MPR121/MPR121.cpp) then matches both the DAT bits and the duty values. This leaves open which part of the mirror is necessary.
- [AN3894, GPIO and LED driver](https://www.nxp.com/docs/en/application-note/AN3894.pdf#page=4) explains why zero duty is a special case. With DAT high, PWM code 0 gives steady high output. The current driver clears DAT for off.

## Bench test for 12 independent pairs

1. Use a separate diagnostic build based on [electrode_relocation.cpp](../../test/electrode_relocation.cpp). Test each board with six sense electrodes (ELE0–5) and the existing high-side LED mode. Attach separate current-limited test LEDs to ELE9 and ELE10 or probe both outputs with a scope. ELE9 is unwired on the instrument.
2. Reproduce the mirrored baseline. Then bypass the brightness mirror and hold DAT[5] and DAT[6] high. Write ELE9 duty to the upper nibble of 0x83 and ELE10 duty to the lower nibble of 0x84. Preserve the other nibbles.
3. Try duty codes (3,12), (12,3), then sweep each from 1 to 15 with the other fixed at 8. Record whether the fixed output changes. Test DAT combinations 00, 01, 10 and 11 at fixed unequal duties to isolate the dependency.
4. Check true off on each side while the other dims. If clearing one DAT bit disrupts the other output, try disabling only that GPIO via GPIOEN while keeping both DAT bits high. Verify darkness, neighbour brightness and clean re-enable. This workaround is unverified.
5. Record board address, DAT, GPIOEN, duty codes and observed outputs here. Only consider a 6+6 layout if both boards pass independent dimming and off, including during normal sensing. Otherwise retain the 11-pad wiring and mirror.
