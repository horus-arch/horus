# horus_msgs

The messages that only make sense inside HORUS: the mode of the system, its behaviors, its calibrations, and the
session with its subject and trials. Data about the person is in `human_msgs`, and everything else uses the standard ROS 2 messages.

## Use

```bash
ros2 interface show horus_msgs/msg/SupervisorState
```

## Interface

| Message, service or action | Content |
|---|---|
| [ExecuteBehavior](action/ExecuteBehavior.action) | run a behavior of a device, such as home or walk |
| [BehaviorInputs](msg/BehaviorInputs.msg), [SetInputs](srv/SetInputs.srv) | what the behavior that runs takes while it runs, such as the targets of a movement by hand, and how to set it |
| [DeviceState](msg/DeviceState.msg) | what a device does, such as ready, moving, stopped or its actuators off, and why; and the behaviors that it has |
| [SwitchDevice](srv/SwitchDevice.srv) | switch a device or only its actuators off or on, or start it again after a failure |
| [SafetyState](msg/SafetyState.msg) | what the safety controller of a device does: idle, follow the reference, or stopped |
| [EmergencyStop](msg/EmergencyStop.msg) | an emergency stop says whether it is pressed |
| [SupervisorState](msg/SupervisorState.msg) | the operating mode, which devices may move in it, what caused it, and what is wrong |
| [Calibrate](action/Calibrate.action) | run a calibration of a node, or give it the values that the operator typed, and save its result for the subject |
| [CalibrationState](msg/CalibrationState.msg), [Calibration](msg/Calibration.msg) | the calibrations of a node, the file that each one uses now, the typed values, and whether the limits of the subject are applied |
| [ListCalibrations](srv/ListCalibrations.srv) | the saved results of a calibration of a unit, the newest first |
| [LoadCalibration](srv/LoadCalibration.srv) | use a saved result again |
| [SessionState](msg/SessionState.msg) | the subject, the trial that is recorded, whether the recorder writes it now, its marks, how the last one ended, and what its recording lacks |
| [SelectSubject](srv/SelectSubject.srv) | select the subject of the next trials |
| [ListSubjects](srv/ListSubjects.srv) | the subjects that exist, also those of a setup that does not run |
| [BodyState](msg/BodyState.msg) | the body of the selected subject: what was measured, and what the model is made from |
| [SetMeasurements](srv/SetMeasurements.srv) | write the body measurements of the selected subject |
| [JointLimits](msg/JointLimits.msg), [SetJointLimits](srv/SetJointLimits.srv) | how far a joint of the subject goes, and how to write it |
| [Sensor](msg/Sensor.msg), [SensorButton](msg/SensorButton.msg) | in SessionState: a driver of the setup, and the services of it that the operator can call |
| [Mark](msg/Mark.msg), [MarkTrial](srv/MarkTrial.srv) | a moment of a trial that the operator marked, with a text; how to make one, or write its text later |
| [SupervisorCommand](srv/SupervisorCommand.srv) | what the operator or a program asks: start, stop, reset, move devices, switch a device or its actuators |
| [ManageLifecycleNodes](srv/ManageLifecycleNodes.srv) | bring the nodes of a setup up or down, all of them or one |
| [SetupState](msg/SetupState.msg) | the setups that can be started, and the one that runs |
| [StartSetup](srv/StartSetup.srv) | start a setup for a subject |
| [StoppedNodes](msg/StoppedNodes.msg) | the nodes that the operator stopped, which is no fault |
