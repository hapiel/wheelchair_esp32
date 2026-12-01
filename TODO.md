- [x] turn off laptop disconnected sound. Do send an error to the laptop when it happens.
- [x] Flip right motor encoder direction
- [ ] Safety check in velocity mode (wheels off the ground, `drive --velocity`): `p` pauses sending ->
      chair stops silently and resumes with the soft ramp; unplug the dongle -> stops with a beep;
      kill switch -> both motors stop.
- [ ] Optional: `vsteps --log logs/vsteps_floor.csv` with someone in the chair, to tune `ff_*`.
- [ ] Phase 3: moves on the chair (`MOVE` / `TURN` / `ARC` / `CIRCLE` + `move <id> done` for Chataigne).
      Not there yet: for now use the Python `turn` / `straight` tools or voice.py. See the phase 3 note
      in motion_plan.md.
- [ ] Maybe: gyro (BNO085) for exact turns regardless of load / tyres / floor.
