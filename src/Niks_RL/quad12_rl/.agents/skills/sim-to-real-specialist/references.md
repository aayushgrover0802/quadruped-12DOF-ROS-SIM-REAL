# References

- Use manufacturer datasheets/manuals for the exact motor variant and firmware; record document revision and URL. No actuator numeric defaults are endorsed by this skill.
- ROS 2 docs: https://docs.ros.org/en/humble/ — installed target is Humble; verify message and timing behavior against the actual bridge.
- Isaac Lab 2.1.0 installed source/config is authoritative for this project's policy runner and export path. Confirm framework-specific normalization/checkpoint semantics before export.
- Domain randomization research claims should be grounded in original papers and checked with `robotics-literature-researcher`.

Measure before tuning. A simulation damping or stiffness value is not automatically a servo's firmware gain.
