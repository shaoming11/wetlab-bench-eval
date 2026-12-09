# Execution provenance incident

Rollout v10 excluded run completed with official score0.75, but is excluded from the clean finalset.

- Two distinct solver starts116.217s apart, with separate Codex homes, and two completion events about6m51s apart. Both histories share one rollout/playerref.
- Grader started after firstcompletion and before secondcompletion. The grading-time snapshot has58screws and the reported feeder_motor/feeder_cartridge identifiers.
- The latest terminal snapshot has57screws and different identifiers. Its firstshelllisting showsoriginalinputsonly; no assistantsteering/resume occurred.

Official report and both submissions are preserved. Cause unknown. do not blame the model for the execution behavior. A new run on the same frozen scenario is required. No grader/source edits or score changes.

