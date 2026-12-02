"""A made-up quad X for the tests (no real drone's numbers: the Lacewing's design is private)."""

from rowpilot.airframe import Quad, Rotor

# ArduCopter quad X: channel 0 front right CCW, 1 back left CCW, 2 front left CW, 3 back right CW.
QUAD = Quad(
    mass=1.0 - 4 * 0.004,  # 1 kg all up
    com=(0.001, -0.0005, 0.035),
    inertia=(0.0035, 0.0055, 0.0085),
    size=(0.36, 0.26, 0.08),
    max_thrust_n=7.0,
    rotors=(
        Rotor("rotor_0", (0.12, -0.10, 0.07), (0.0, 0.0, 0.0), "prop_front_right.stl", 0, True),
        Rotor("rotor_1", (-0.12, 0.10, 0.07), (0.0, 0.0, 0.0), "prop_back_left.stl", 1, True),
        Rotor("rotor_2", (0.12, 0.10, 0.07), (0.0, 0.0, 0.0), "prop_front_left.stl", 2, False),
        Rotor("rotor_3", (-0.12, -0.10, 0.07), (0.0, 0.0, 0.0), "prop_back_right.stl", 3, False),
    ),
)
