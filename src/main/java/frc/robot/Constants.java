package frc.robot;

public class Constants {

    public final class TalonFXConstants{
        public static final int kLeftFrontID = 0;
        public static final int kRightFrontID = 1;
        public static final int kLeftBackID = 2;
        public static final int kRightBackID = 3;
        public static final int kPigeonID = 4;

        public static final double kWheelDiameter = 0.145; // btw wheel diameter and gear ratio are just random numbers
        public static final double kGearRatio = (1.0/9.0);
        public static final double kTrackWidth = 0.7;
        
        public static final double kMaxSpeed = 4.0;
        public static final double kMaxRotSpeed = Math.PI;

        public static final double kRotationsToMeters = (kWheelDiameter * Math.PI) / kGearRatio;
    }
}
