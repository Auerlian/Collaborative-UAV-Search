# Risk management and rescue

Run these from the repository root:

```sh
python3 risk_example.py
python3 -m unittest test_risk_management -v
```

Start with the two examples in `risk_example.py`. They use mock routes, sightings and
operator input so the coordination rules can be followed without launching Gazebo.

- **Two blockers at one doorway.** Mapping sees debris and perception sees a fallen
  shelf. Mission control asks the UAV to stop and waits for confirmation before
  sending another UAV round the side door. Clearing the debris leaves the shelf's
  keep-out active. An expired clearance raises a review.
- **Lost UAV.** Mission control keeps the last known area closed. A teammate who
  can observe the UAV takes a safe route to a stand-off point. After a mock
  observation confirms the UAV is down, the operator records that it was removed.
  The original task can then be reassigned.

## Where to look in the code

| Question | Function |
| --- | --- |
| What closes a region? | `RiskRegister.open_restriction()` records the evidence and adds one keep-out for that risk. |
| Which routes can be flown? | Pass `active_constraints()` to the scheduler. It checks new and refreshed routes. An affected attempt keeps its owner until it is resolved. |
| What happens when a UAV goes missing? | `contact_lost()` opens an incident. `request_investigation()` creates work for a capable Investigator with a safe route. |
| What if the UAV is talking again? | `contact_restored()` records the reconnect. The area stays closed until operator clearance. |
| Who can reopen the route? | `clear_restriction()` checks fresh evidence from the source that reported the blockage. `confirm_by_operator()` records an authorised clearance and checks all the named risks before lifting any. |

The risk register keeps the evidence, restrictions and incidents in dictionaries.
The scheduler owns assignments and cancellation. Collaboration handles contact
gaps and includes any unresolved incident IDs in the fleet closeout event.
A downed confirmation stays in place if a later observation is inconclusive.

The mock range and bearing label illustrates what an Investigator could report.
Flight stops, physical recovery and localisation need separate inputs from their
owners. The example uses operator names as a mock authorisation check.
