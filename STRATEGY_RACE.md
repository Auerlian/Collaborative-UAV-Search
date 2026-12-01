# Saved experiments

Start Mission Control with `python3 mission_server.py --open`.

- Open `#/demo/strategy` for saved Strategy Race runs, or use `/?run=<run-id>#/all`. The generation picker loads the lanes already in the file.
- Open **Saved fleet experiments** from Fleet Coordination, or go to `#/demo/fleet-replays`. Pick a saved fleet plan and a seed to replay it with the original mock simulator.
- Use **Replay Mission** on the Final Mission page for Gazebo recordings. These play the recorded frames and maps.

To view a copy stored elsewhere, pass its run folder with `--runs <folder> --no-fixture`. Saved strategy JSON files belong directly in that folder, fleet experiments in `evolution/`, and Gazebo recordings in `missions/<run-id>/live/`.
