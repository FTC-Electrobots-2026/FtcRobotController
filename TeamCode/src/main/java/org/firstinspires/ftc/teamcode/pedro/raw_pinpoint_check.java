package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

    @TeleOp(name = "Raw Pinpoint Check", group = "Debug")
    public class raw_pinpoint_check extends LinearOpMode {
        @Override
        public void runOpMode() {
            // Replace "pinpoint" with your exact device name from Robot Config
            GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
            pinpoint.resetPosAndIMU();

            waitForStart();

            while (opModeIsActive()) {
                pinpoint.update();
                telemetry.addData("Status", pinpoint.getDeviceStatus());
                telemetry.addData("X (in)", pinpoint.getPosX(DistanceUnit.INCH));
                telemetry.addData("Y (in)", pinpoint.getPosY(DistanceUnit.INCH));
                telemetry.update();
            }
        }
    }


