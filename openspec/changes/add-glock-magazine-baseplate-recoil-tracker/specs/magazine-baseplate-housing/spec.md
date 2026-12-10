# Magazine base plate housing

## Purpose

Carry the Nano 33 BLE Sense Rev2 and its battery in a Glock magazine base
plate — either attached to the OEM base plate or as our own OEM-style base
plate containing the device — printable on a Bambu Lab printer, surviving
recoil, handling, and reload drops while preserving magazine function and
keeping the sensor frame bore-aligned.

## ADDED Requirements

### Requirement: Housing carries the electronics

The housing SHALL hold one Nano 33 BLE Sense Rev2 and one small LiPo battery
securely under recoil, handling, and reload drops, without adhesives that
prevent board replacement.

#### Scenario: Retention under recoil and handling

- **WHEN** the pistol is fired and the magazine is handled, inserted, and
  removed
- **THEN** the board and battery remain seated with no measurable shift of
  the sensor relative to the housing

### Requirement: Magazine function is preserved

The device SHALL seat fully in the magwell along the magazine insertion axis
(about 22 degrees from vertical), engage the magazine catch, and drop free
on release. It SHALL NOT affect feeding. An integrated base plate variant
SHALL retain the magazine spring insert exactly as the OEM floor plate
does.

#### Scenario: Seat and drop free

- **WHEN** the user inserts the magazine along its insertion axis and
  presses the magazine release
- **THEN** the magazine seats with a positive click and drops free without
  binding

#### Scenario: Spring retention on drop

- **WHEN** the magazine is dropped on a hard surface as in a reload
- **THEN** the magazine does not disassemble and the spring insert stays
  retained

#### Scenario: Feeding is unaffected

- **WHEN** the magazine is loaded and cycled through the pistol
- **THEN** feeding behavior is identical to the same magazine with its OEM
  floor plate

### Requirement: Touches only the magazine

The device SHALL interact with the magazine alone. No pistol part is
modified, retained, or blocked, and with the magazine removed the pistol is
factory configuration.

#### Scenario: Factory pistol

- **WHEN** the device magazine is removed from the pistol
- **THEN** the pistol shows no modification and needs no restoration step

### Requirement: Drop and abuse survivability

The housing and its retention SHALL survive a documented drop test — the
loaded magazine dropped from a stated handling height onto a hard surface a
stated number of times — without loss of electronics retention, sensor
shift beyond tolerance, or magazine disassembly.

#### Scenario: Reload-drop survival

- **WHEN** the documented drop test is executed
- **THEN** the electronics retention, sensor alignment, and magazine
  integrity all pass re-inspection

### Requirement: Printed on a Bambu Lab printer

The housing SHALL be printable on a Bambu Lab printer (X1C or P1S class
with hardened nozzle) in fiber-filled nylon (PAHT-CF or PA6-CF) or
polycarbonate blend, with TPU reserved for shock-isolating features. The
design SHALL state wall thickness, print orientation, and support strategy,
and SHALL ship as print-ready 3D artifacts: native CAD plus STEP and a
3MF/STL with a Bambu Studio profile.

#### Scenario: Print and fit

- **WHEN** the housing is printed in the stated material and orientation
- **THEN** it fits the target magazine without post-machining and the board
  slides into its cavity with light retention

#### Scenario: Print-ready handoff

- **WHEN** the 3D files are handed to someone with a Bambu Lab printer
- **THEN** they can slice and print with the shipped profile without
  redesign or guesswork

### Requirement: Service access

The housing SHALL expose the board's USB-C connector for programming and
charging, and SHALL make at least one status LED visible, with the magazine
out of the pistol.

#### Scenario: Program and charge

- **WHEN** the user connects a USB-C cable to the magazine out of the pistol
- **THEN** the board can be programmed and the battery charged without
  removing the board from the housing

### Requirement: Known sensor frame

The housing SHALL define the sensor frame relative to the bore: X along the
bore (toward the muzzle), Y lateral, Z up, when the pistol is held level,
within a stated tolerance the firmware can rely on.

#### Scenario: Known sensor frame

- **WHEN** the housing is seated in the pistol and the pistol is held level
- **THEN** the sensor axes align with the bore-defined frame within the
  stated tolerance

### Requirement: Recoil survivability

The housing and its retention SHALL survive a documented round count of 9 mm
live fire without cracking, loosening, or losing sensor alignment.

#### Scenario: Sustained live fire

- **WHEN** the documented round count is fired
- **THEN** the housing passes re-inspection of retention and alignment
