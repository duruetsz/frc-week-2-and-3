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
        /* gear ratio = teeth in output gear : teeth in input gear
        i cant say anything "too technical" idk much about this T-T
        */
        public static final double kTrackWidth = 0.7;
        
        public static final double kMaxSpeed = 4.0; // for slew rate limiter and chassis speeds
        public static final double kMaxRotSpeed = Math.PI; // some radian thing idk i didnt understand it fully yet

        // pid
        public static final double kPropotional = 2.0;
        public static final double kIntegral = 0.0;
        public static final double kDerivative = 0.4;
        // for ff but i feel so sad that i cant use sysid rn
        // btw speed ​​tells you how fast youre going and velocity includes which direction youre going
        public static final double kS = 0.0; // static friction
        public static final double kV = 0.0; // velocity
        public static final double kA = 0.0; // acceleration

        public static final double kRotationsToMeters = (kWheelDiameter * Math.PI) / kGearRatio;

        // current limit thing
        public static final double kSupplyCurrentLimit = 50.0; // current drawn by motor
        public static final double kStatorCurrentLimit = 40.0; // current in motor
    }
}
