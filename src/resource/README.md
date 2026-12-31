# Control Station Resources

[ArmLab](../../README.md) · [Control station](../control_station.py) · [System guide](../../docs/SYSTEM.md)

Edit [armlab_gui.ui](armlab_gui.ui) in Qt Designer. The
[control station](../control_station.py) connects the widgets to motion
commands and display updates, and sets the twelve user button labels at startup.

## Regenerate the Python Interface

Run this command from `src/resource/` after changing the layout. It replaces
[ui.py](ui.py), which the project originally generated with PyQt5 5.15.9.

```bash
pyuic5 armlab_gui.ui -o ui.py
```

## Configuration

[config_parse.py](config_parse.py) reads a DH CSV by skipping the header and
preserving the column order. The [sample CSV](../../config/rx200_dh.csv)
contains five zero rows. [RXArm.get_ee_pose](../rxarm.py) defines the home
transform and five screw axes directly. The [PoX CSV](../../config/rx200_pox.csv)
and its reader are placeholders.
