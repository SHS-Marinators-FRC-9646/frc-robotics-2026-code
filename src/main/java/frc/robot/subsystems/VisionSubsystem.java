package frc.robot.subsystems;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.LimelightHelpers;

/** Read-only debug subsystem: reports which AprilTag the Limelight sees and where it thinks the robot is. */
public class VisionSubsystem extends SubsystemBase {
    // Printing every 20 ms loop floods the console and can cause loop overruns.
    private static final double kPrintPeriodSeconds = 1.0;

    private final String cameraName;
    private double lastPrintTime = 0;

    public VisionSubsystem(String cameraName) {
        this.cameraName = cameraName;
    }

    @Override
    public void periodic() {
        boolean hasTarget = LimelightHelpers.getTV(cameraName);
        int tagId = (int) LimelightHelpers.getFiducialID(cameraName);
        // MegaTag1 (no gyro needed) in WPILib blue-alliance field coordinates.
        LimelightHelpers.PoseEstimate estimate = LimelightHelpers.getBotPoseEstimate_wpiBlue(cameraName);
        boolean hasPose = estimate != null && estimate.tagCount > 0;

        SmartDashboard.putBoolean("VisionDebug/HasTarget", hasTarget);
        SmartDashboard.putNumber("VisionDebug/TagId", hasTarget ? tagId : -1);
        if (hasPose) {
            SmartDashboard.putNumberArray("VisionDebug/Pose", new double[] {
                estimate.pose.getX(), estimate.pose.getY(), estimate.pose.getRotation().getDegrees()
            });
        }

        double now = Timer.getFPGATimestamp();
        if (now - lastPrintTime < kPrintPeriodSeconds) {
            return;
        }
        lastPrintTime = now;

        if (!hasTarget) {
            System.out.println("[Vision " + cameraName + "] no tag in view");
        } else if (!hasPose) {
            System.out.printf("[Vision %s] tag %d, tx=%.1f deg, no pose (field map uploaded?)%n",
                cameraName, tagId, LimelightHelpers.getTX(cameraName));
        } else {
            System.out.printf("[Vision %s] tag %d, tx=%.1f deg | robot x=%.2f m, y=%.2f m, heading=%.1f deg | %d tag(s), %.2f m away%n",
                cameraName, tagId, LimelightHelpers.getTX(cameraName),
                estimate.pose.getX(), estimate.pose.getY(), estimate.pose.getRotation().getDegrees(),
                estimate.tagCount, estimate.avgTagDist);
        }
    }
}
