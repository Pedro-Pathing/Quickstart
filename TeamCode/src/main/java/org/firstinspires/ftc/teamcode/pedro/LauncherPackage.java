package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class LauncherPackage {

    private DcMotorEx pollLauncher;
    private DcMotorEx nectLauncher;
    private Servo pollTurret;
    private Servo nectTurret;
    //private Servo angular;
    private DcMotor feeder;
    //private CRServo back_feed;
    private double nectarvelocity = 1710;
    private double pollenvelocity = 1545;
    private final double k_p = 0.00013;
    private boolean xWasPressed = false;

    private Gamepad gamepad;

    private Command teleGoLaunch;
    private Telemetry telemetry;
    private Aim aim;


    public LauncherPackage(HardwareMap hardwareMap, Gamepad gamepad, Telemetry telemetry, Aim aim, Constants.TeleopMode teleopMode) {
        this.pollLauncher = hardwareMap.get(DcMotorEx.class, "pollLauncher");
        this.nectLauncher = hardwareMap.get(DcMotorEx.class, "nectLauncher");
//        this.hood = hardwareMap.get(Servo.class, "hood");
        this.pollTurret = hardwareMap.get(Servo.class, "pollTurret");
        this.nectTurret = hardwareMap.get(Servo.class, "nectTurret");
        this.feeder = hardwareMap.get(DcMotor.class, "feeder");
        feeder.setDirection(DcMotorSimple.Direction.REVERSE);
        //this.back_feed = hardwareMap.get(CRServo.class, "back_feed");
        //this.angular = hardwareMap.get(Servo.class, "angular");
        this.gamepad = gamepad;
        this.telemetry = telemetry;
        this.aim = aim;

        this.teleGoLaunch = totalLaunch();
        pollTurret.setDirection(Servo.Direction.REVERSE);
        pollTurret.setPosition(.5);
        nectTurret.setDirection(Servo.Direction.REVERSE);
        nectTurret.setPosition(.5);
        //this.angular.setPosition(0.5);
        //back_feed.setDirection(DcMotorSimple.Direction.REVERSE);


    }


    public Command autoTurret45Deg() {
        return Command.build()
                .setStart(() -> {
                    pollTurret.setPosition(0.6);
                })
                .setExecute(() -> {
                    //angular.setPosition(0.5);
                })
                .setDone(() -> {
                    // return true to end the command
                    return true;
                });
    }
    public Command autoTurret45NegDeg() {
        return Command.build()
                .setStart(() -> {
                    pollTurret.setPosition(0.4);
                })
                .setExecute(() -> {
                    //angular.setPosition(0.5);
                })
                .setDone(() -> {
                    // return true to end the command
                    return true;
                });
    }

    public Command autoTurret90Deg() {
        return Command.build()
                .setStart(() -> {
                    pollTurret.setPosition(0.5);
                })
                .setExecute(() -> {
                    //angular.setPosition(0.5);
                })
                .setDone(() -> {
                    // return true to end the command
                    return true;
                });
    }
    public Command angle() {
        return Command.build()
                .setStart(() -> {
                    // executed on start
                })
                .setExecute(() -> {
                    //angular.setPosition(0.5);
                })
                .setDone(() -> {
                    // return true to end the command
                    return true;
                });
    }

    public Command launching() {
        return Command.build()
                .setStart(() -> {
                    // executed on start
                })
                .setExecute(() -> {
                    pollLauncher.setVelocity(pollenvelocity);
                    nectLauncher.setVelocity(nectarvelocity);
                })
                .setDone(() -> {
                    // return true to end the command
                    return (
                            pollLauncher.getVelocity() >= pollenvelocity * 0.95
                                    && nectLauncher.getVelocity() >= nectarvelocity * 0.95
                    );
                });
    }

    public Command stopLaunching() {
        return Command.build()
                .setStart(() -> {
                    pollLauncher.setVelocity(0);
                    nectLauncher.setVelocity(0);
                })
                .setExecute(() -> {

                })
                .setDone(() -> {
                    // return true to end the command
                    return true;
                });
    }


    public Command feeding() {
        return Command.build()
                .setStart(() -> {
                    // executed on start
                    feeder.setPower(0.9);
                    //back_feed.setPower(1);
                })
                .setExecute(() -> {
                })
                .setDone(() -> {
                    // return timer.
                    return (pollLauncher.getVelocity() >= pollenvelocity * 0.95
                            && nectLauncher.getVelocity() >= nectarvelocity * 0.95); //return true after 5s?
                })
                .setEnd(endCondition -> {
                    feeder.setPower(0);
                });
    }

    public Command autoFeeding() {
        return Command.build()
                .setStart(() -> {
                    // executed on start
                    feeder.setPower(0.9);
                    //back_feed.setPower(1);
                })
                .setExecute(() -> {
                })
                .setDone(() -> {
                    // return timer.
                    return (pollLauncher.getVelocity() >= pollenvelocity * 0.95
                            && nectLauncher.getVelocity() >= nectarvelocity * 0.95); //return true after 5s?
                })
                .setEnd(endCondition -> {
                    feeder.setPower(0);
                });
    }

    public Command stopFeeding() {
        return Command.build()
                .setStart(() -> {
                    // executed on start
                    feeder.setPower(0);
                    //back_feed.setPower(0);
                })
                .setExecute(() -> {
                })
                .setDone(() -> {
                    // return timer.
                    return true; //return true after 5s?
                });
    }

    public Command xPressed(boolean xWasPressed) {
        return Command.build()
                .setStart(() -> {
                    // executed on start
                    //back_feed.setPower(0);
                })
                .setExecute(() -> {
                })
                .setDone(() -> {
                    // return timer.
                    return xWasPressed; //return true after 5s?
                });
    }

    public Command turretCorrecting(double x, double y, double rh) {
        return Command.build()
                .setStart(() -> {
                    // executed on start
                })
                .setExecute(() -> {
                    correctTurret(x, y, rh);
                })
                .setDone(() -> {
                    // return timer.
                    return true;
                });
    }

    public Command totalLaunch() {
        return deadline(
                xPressed(xWasPressed),
                sequential(
                        //rotating(),
                        launching(),
                        feeding()
                        //waitMs(5000)
                ),
                angle()
        );
    }

    public Command autoTotalLaunch() {
        return sequential(
                //rotating(),
                deadline(
                    waitMs(2000),

                    sequential(
                        launching(),
                        feeding()
                    )
                ),
                stopLaunching(),
                stopFeeding()
        );
    }


    public void correctTurret(double x, double y, double rh) {
        aim.update();
        double error = aim.getXDegrees();
        if (Math.abs(error) == 0) {

            //hive pose = (57, 60)
            double distanceX = 57 - x;
            double distanceY = 60 - y;
            double radians = Math.atan2(distanceY, distanceX);
            //error = Math.toDegrees(radians);
            double turrDegrees = -522 * pollTurret.getPosition() + 522/2;
            double errorDegrees1 = rh + turrDegrees - error;
            double predictedPos01 = (errorDegrees1 - 522/2) / -522;
            double errorDegrees2 = 360 - errorDegrees1;
            double predictedPos02 = (errorDegrees2 - 522/2) / -522;

//            if  (predictedPos01 > 1) {
//                error = errorDegrees2;
//            }
//            else if (predictedPos02 < 0) {
//                error = errorDegrees1;
//            } else {
//                if (Math.abs(errorDegrees1) < Math.abs(errorDegrees2)) {
//                    error = errorDegrees1;
//                } else {
//                    error = errorDegrees2;
//                }
//            }
//            if (Math.abs(errorDegrees1) > Math.abs(errorDegrees2)) {
//                error = errorDegrees2;
//            } else {
//                error = errorDegrees1;
//            }

//            if(predictedPos01 < 1 && predictedPos01 > 0) { //only works on left
//                error = errorDegrees1;
//            }
//            else {
//                error = errorDegrees2;
//            }
////            if (errorDegrees1.abs() < errorDegrees2.abs()) {
////                error = 1;
////            } else {
////                error = -1;
////            }
////            //getPose and do arctan(x/y)
        }

            //Xdegrees is relative to the april tag
            //if(aprilTagIsSeen)
            //straight - xDegrees
            //Pose aprilPose = new Pose(xCoord, yCoord, );
            // if negative move to the left
            // if positive move to the right
             //0.0005, 7
//            if (Math.abs(error) < 5) {
//                k_p = 0.0005;
//            }
        double movement = k_p * error;

            double pos = pollTurret.getPosition() + movement;
            pos = Math.max(Math.min(pos, 1), 0);
            pollTurret.setPosition(pos);
            nectTurret.setPosition(pos);


            telemetry.addData("error: ", "%.2f", error);
        }

        public void update (double x, double y, double rh){
            correctTurret(x, y, rh);
            //angular.setPosition(0.5);

            if (gamepad.yWasPressed()) {
                if (teleGoLaunch.isScheduled()) {
                    telemetry.addLine("goLaunch has been scheduled");
                } else {
                    teleGoLaunch.schedule();
//                Scheduler.schedule(goLaunch);
                    telemetry.addLine("schedule goLaunch");
                }
            }
            if (gamepad.xWasPressed()) {
                if (teleGoLaunch.isScheduled()) {
                    teleGoLaunch.cancel();
                }
                pollLauncher.setVelocity(0);
                nectLauncher.setVelocity(0);
                feeder.setPower(0);
                xWasPressed = true;
                //back_feed.setPower(0);
            }

            if (gamepad.aWasPressed()) {

                feeder.setPower(1);
                //back_feed.setPower(1);
            }

            if (gamepad.dpadDownWasPressed()) {
                nectarvelocity -= 5;
                if (nectarvelocity < 600) {
                    nectarvelocity = 600;
                }
            }

            if (gamepad.dpadUpWasPressed()) {
                nectarvelocity += 5;
                if (nectarvelocity > 2700) {
                    nectarvelocity = 2700;
                }
            }
            xWasPressed = false;



            telemetry.addLine("launcher.update");
            telemetry.addData("pollTurret position: ", "%.2f", pollTurret.getPosition());
            telemetry.addData("nectTurret position: ", "%.2f", nectTurret.getPosition());
            telemetry.addData("velocity: ", "%.0f", nectarvelocity);
            telemetry.addData("k_p: ", "%.6f", k_p);
        }
    }
