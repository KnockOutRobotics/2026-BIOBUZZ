package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.ivy.Subsystem;
import org.firstinspires.ftc.teamcode.util.CRServoPair;

public class Transfer implements Subsystem {
    CRServoPair xWheels;

    public Transfer(HardwareMap hwm) {
        xWheels = new CRServoPair(hwm, "xWheelsLeader", "xWheelsFollower", false);
    }
}
