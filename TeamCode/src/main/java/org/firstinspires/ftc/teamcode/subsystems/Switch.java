package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.ivy.Subsystem;

public class Switch implements Subsystem {

    Servo transferPivot;
    CRServo transferRoller;

    enum Position {

        //TODO:
        //set the correct positions for servo
        //create opmode that doesn't power anyting but lets you move everyting (ie. no brake behavior)
        //and have it read out all encoder outputs. this will let you move items to positions and record
        //from there.
        NECTAR(0.0),
        POLLEN(0.0);

        private double servoPosition;

        Position(double servoPostion){
            this.servoPosition = servoPostion;
        }
    }
    public Switch(HardwareMap hwm) {
        transferPivot = hwm.get(Servo.class, "transferPivot");
        transferRoller = hwm.get(CRServo.class, "transferRoller");

        transferRoller.setDirection(CRServo.Direction.FORWARD);
    }

    public CommandBuilder selectNectar(){
        return Commands.instant(() -> transferPivot.setPosition(Position.NECTAR.servoPosition));
    }

    public CommandBuilder selectPollen(){
        return Commands.instant(() -> transferPivot.setPosition(Position.POLLEN.servoPosition));
    }

    public CommandBuilder feed(){
        return Commands.instant(() -> transferRoller.setPower(1));
    }

    public CommandBuilder stop(){
        return Commands.instant(() -> transferRoller.setPower(0));
    }
}

