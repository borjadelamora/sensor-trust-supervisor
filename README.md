# sensor-trust-supervisor

Supervisory layer for a simulated quadcopter that keeps the mission going when sensors fail
or get attacked: GPS spoofing, optical-flow tampering, camera blackout. The core idea is to
keep an explicit per-sensor trust state by cross-checking sensors against independent
estimates of the same quantity, and to use a behaviour tree to fall back onto whatever
navigation source is still trustworthy, instead of blindly trusting the EKF.

Grew out of my Spring 2026 research on UAV sensor attacks.

**Status:** the scripted mission flies, the injector replays eleven seeded attack scenarios,
three monitors (GNSS, optical flow, camera) publish live trust reports and an arbiter turns
those into a per-sensor trust state. Next is flying the attacks against it. Kept runs live in
[experiments/](experiments/), the current shape of the system in
[docs/architecture.md](docs/architecture.md).

Stack: Ubuntu 22.04 (WSL2) · ROS 2 Humble · Gazebo Harmonic · PX4 SITL, with
BehaviorTree.CPP to come for the supervisor. C++ for the framework itself, Python for attack
injection and analysis. Versions are pinned in [tools/SETUP.md](tools/SETUP.md).

Rough plan and milestones: [PLAN.md](PLAN.md).

## Licence

This project is source-available and not open source. Anyone may read the code online. The
[Non-Commercial Civilian Licence 1.0](LICENSE) sets the terms for using this version. In short:

- You may run and change the code for non-commercial research, teaching, study and personal
  projects, and share it free of charge under the same licence. You do not have to ask.
- Military, defence, weapons, intelligence and other national security use is not licensed,
  whether the code is changed or not, and I do not give permission for it. That includes
  research and testing, any work done by, with or for armed forces, a defence ministry, an
  intelligence agency or an arms company, and any project that one of them funds, even partly.
  Section 2 has the full definition.
- Any other use needs my written permission first. That includes use by or for a business, the
  police or a border authority, and any project that one of them pays for, even partly. To ask,
  or if you are unsure, write to borja@borjadelamora.com and say who you are and how you want
  to use it.
- Appointed peer reviewers, my examiners and employers I have applied to may run it for their
  assessment, whatever their field.

Versions published before this licence was added stay under MIT.
