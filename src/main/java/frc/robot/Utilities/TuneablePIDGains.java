package frc.robot.Utilities;

import java.util.function.Consumer;
import java.util.function.Supplier;

import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class TuneablePIDGains implements Supplier<PIDGains>{
    private final LoggedNetworkNumber kP;
    private final LoggedNetworkNumber kI;
    private final LoggedNetworkNumber kD;
    private final LoggedNetworkNumber kS;
    private final LoggedNetworkNumber kV;
    private final LoggedNetworkNumber kA;
    private final LoggedNetworkNumber kG;

    private final boolean tuningEnabled;
    private PIDGains gains;

    public TuneablePIDGains(String prefix, boolean tuningEnabled, PIDGains defaultGains){
        this.tuningEnabled = tuningEnabled;
        this.gains = defaultGains;

        if(tuningEnabled){
            kP = new LoggedNetworkNumber(prefix+"/kP", defaultGains.kP);
            kI = new LoggedNetworkNumber(prefix+"/kI", defaultGains.kI);
            kD = new LoggedNetworkNumber(prefix+"/kD", defaultGains.kD);
            kS = new LoggedNetworkNumber(prefix+"/kS", defaultGains.kS);
            kV = new LoggedNetworkNumber(prefix+"/kV", defaultGains.kV);
            kA = new LoggedNetworkNumber(prefix+"/kA", defaultGains.kA);
            kG = new LoggedNetworkNumber(prefix+"/kG", defaultGains.kG);
        } else {
            kP = kI = kD = kS = kV = kA = kG = null;
        }
    }

    @Override
    public PIDGains get(){
        return gains; 
    }

    public void ifChanged(Consumer<PIDGains> onChange){
        if(!tuningEnabled) return;

        PIDGains newGains = new PIDGains(kP.get(), kI.get(), kD.get(), kS.get(), kV.get(), kA.get(), kG.get());

        if(!newGains.equals(gains)){
            gains = newGains;
            onChange.accept(gains);
        }
    }
}
