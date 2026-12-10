from pug_teleop.shaping import TeleopConfig, TeleopShaper


def test_stand_and_sit_buttons_are_edge_triggered():
    shaper = TeleopShaper(TeleopConfig())
    buttons = [0] * 10

    buttons[0] = 1
    shaper.on_joy([], buttons, 0.0)
    assert shaper.step(0.0)[1] == ['STAND']

    shaper.on_joy([], buttons, 0.1)
    assert shaper.step(0.1)[1] == []

    buttons[0] = 0
    buttons[1] = 1
    shaper.on_joy([], buttons, 0.2)
    assert shaper.step(0.2)[1] == ['SITTING']

    shaper.on_joy([], buttons, 0.3)
    assert shaper.step(0.3)[1] == []
