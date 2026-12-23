"""Exercise the Classic SPP mass selector without a serial port or Tk display."""
from pathlib import Path
import sys
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from classic_spp_dashboard import Dashboard, MASS_COMMANDS, SPPReader


def main():
    app = Dashboard.__new__(Dashboard)
    app.reader = SPPReader(None)
    app.reader.thread = Mock()
    app.reader.thread.is_alive.return_value = True
    app.mass_button = Mock()
    app.status = Mock()
    app._maze_write_busy = lambda: False
    app.test_stream_running = app.onebox_start_pending = False
    app.mtest_running = app.maze_running = False
    app.menu_ready = False
    app._handle_mass("MASS,VALUES,g=120")
    app.mass_button.configure.assert_not_called()
    app.menu_ready = True
    app._handle_mass("MASS,VALUES,g=120")
    app.mass_button.configure.assert_called_once_with(text="Robot: 120 g", state="normal")
    app._set_robot_mass(MASS_COMMANDS["130"])
    assert app.reader.commands.get_nowait() == b"]"
    app._handle_mass("MASS,REJECT,BUSY")
    app._handle_mass("MASS,APPLIED,g=125")
    assert app.mass_button.configure.call_count == 1
    app._handle_mass("MASS,APPLIED,g=130")
    app.mass_button.configure.assert_called_with(text="Robot: 130 g", state="normal")
    app.reader.motion_lease.set()
    app._set_robot_mass(MASS_COMMANDS["120"])
    assert app.reader.commands.empty()
    app.reader.motion_lease.clear()
    app._set_robot_mass(MASS_COMMANDS["120"])
    assert app.reader.commands.get_nowait() == b"["
    assert not app.reader.send_menu(b"125")
    print("PASS spp_mass_test")


if __name__ == "__main__":
    main()
