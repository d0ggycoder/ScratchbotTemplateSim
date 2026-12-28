package frc.robot.Utilities;

public class PIDGains implements Cloneable{
    public static final PIDGains kZero = new PIDGains(0, 0, 0, 0, 0, 0, 0);

    public final double kP;
    public final double kI;
    public final double kD;
    public final double kS;
    public final double kV;
    public final double kA;
    public final double kG;

    public PIDGains(double kP, double kI, double kD, double kS, double kV, double kA, double kG){
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kS = kS;
        this.kV = kV;
        this.kA = kA;
        this.kG = kG;
    };

    public PIDGains withP(double kP){
        return new PIDGains(kP, kI, kD, kS, kV, kA, kG);
    }

    public PIDGains withI(double kI){
        return new PIDGains(kP, kI, kD, kS, kV, kA, kG);
    }

    public PIDGains withD(double kD){
        return new PIDGains(kP, kI, kD, kS, kV, kA, kG);
    }

    public PIDGains withS(double kS){
        return new PIDGains(kP, kI, kD, kS, kV, kA, kG);
    }

    public PIDGains withV(double kV){
        return new PIDGains(kP, kI, kD, kS, kV, kA, kG);
    }

    public PIDGains withA(double kA){
        return new PIDGains(kP, kI, kD, kS, kV, kA, kG);
    }

    public PIDGains withG(double kG){
        return new PIDGains(kP, kI, kD, kS, kV, kA, kG);
    }

    @Override
    public PIDGains clone(){
        return new PIDGains(kP, kI, kD, kS, kV, kA, kG);
    }
 
    @Override
    public boolean equals(Object obj){
        if(!(obj instanceof PIDGains)) return false;
        PIDGains other = (PIDGains)obj;
        return this.kP == other.kP &&
               this.kI == other.kI &&
               this.kD == other.kD &&
               this.kS == other.kS &&
               this.kV == other.kV &&
               this.kA == other.kA &&
               this.kG == other.kG;
    }    
}
