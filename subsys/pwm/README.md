# halos-pwm

Shared PWM signals and provider operations based on Linux
`include/linux/pwm.h`. A consumer borrows a provider and its transport.
Periods are nanoseconds. The provider chooses a supported period and
maps the duty fraction to its counter. The off state is distinct from
zero duty. A modulated signal borrows a sequence of percentages for
the duration of setup. Pin polarity, muxing and hardware RAM allocation
are provider or platform details.

T1 covers full-width period arithmetic and pattern validation. T3
checks active-count bounds over symbolic short pulses. Hardware-specific
limits and bus behavior are tested in the providers and consumers.
