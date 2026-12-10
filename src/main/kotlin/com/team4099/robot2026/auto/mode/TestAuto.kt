package com.team4099.robot2026.auto.mode

import bline.commands.FollowPathV2
import bline.path.Path
import org.wpilib.command2.WrapperCommand

class TestAuto(pathBuilder: (Path) -> FollowPathV2) :
    WrapperCommand(pathBuilder(pathOne).withPoseReset()) {
  companion object {
    val pathOne = Path("2027testabc")
  }
}
