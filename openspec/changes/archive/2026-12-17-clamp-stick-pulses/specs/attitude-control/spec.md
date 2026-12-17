## MODIFIED Requirements

### Requirement: Pitch and roll sticks set angle setpoints without truncation
The pitch and roll sticks SHALL map linearly to angle setpoints within the configured limits, keeping fractions of a degree. A stick pulse outside the stick range SHALL be treated as the nearest end of the range, so the angle setpoint never exceeds the configured maximum angle.

#### Scenario: Small stick deflection
- **WHEN** the pitch stick moves a small amount that corresponds to 0.4°
- **THEN** the pitch setpoint is 0.4°, not 0°

#### Scenario: Full deflection
- **WHEN** the roll stick is at full deflection
- **THEN** the roll setpoint is the configured maximum angle

#### Scenario: Pulse beyond the stick range
- **WHEN** the roll stick pulse is above the stick range's maximum
- **THEN** the roll setpoint is the configured maximum angle, as at full deflection

#### Scenario: Lost pulse
- **WHEN** the pitch stick pulse reads 0 µs
- **THEN** the pitch setpoint is the configured maximum angle, not beyond it

### Requirement: Yaw uses heading hold
The yaw stick SHALL command a turn rate that moves the heading setpoint; with the stick centred the heading setpoint SHALL stay where it is. The heading setpoint SHALL wrap within a full circle. A yaw stick pulse outside the stick range SHALL be treated as the nearest end of the range, so the commanded turn rate never exceeds the configured maximum.

#### Scenario: Stick centred
- **GIVEN** the craft is Armed with the yaw stick centred
- **WHEN** the craft is pushed off its heading
- **THEN** the heading setpoint is unchanged and the yaw correction acts to return to it

#### Scenario: Turning past north
- **GIVEN** the heading setpoint is 359°
- **WHEN** the pilot applies right yaw for long enough to turn 2°
- **THEN** the heading setpoint is 1°

#### Scenario: Yaw correction takes the short way round
- **GIVEN** the heading setpoint is 1° and the heading is 359°
- **WHEN** the controller steps
- **THEN** the yaw error is +2°, not −358°

#### Scenario: Yaw pulse beyond the stick range
- **WHEN** the yaw stick pulse is above the stick range's maximum
- **THEN** the commanded turn rate is the configured maximum, as at full deflection
