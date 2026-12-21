package frc.robot.Utilities.LivePIDTuners;

import java.util.ArrayList;
import java.util.EnumSet;
import java.util.HashMap;
import java.util.function.Consumer;

import edu.wpi.first.networktables.MultiSubscriber;
import edu.wpi.first.networktables.NetworkTableEvent;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.NetworkTableListenerPoller;
import edu.wpi.first.networktables.PubSubOption;

public class LivePIDTuner {
    private static final String TUNER_TABLE_PREFIX = "/LiveTuner/";
    private static final NetworkTableInstance NT_INST = NetworkTableInstance.getDefault();
    private static final String[] PID_FIELD_NAMES = {
        "/kP",
        "/kI",
        "/kD",
        "/kV",
        "/kS"
    };
    private static final ArrayList<LivePIDTuner> INST_LIST = new ArrayList<>();
    
    private final MultiSubscriber subscriber;
    private final Consumer<double[]> PIDSetter;
    private final NetworkTableListenerPoller poller;
    private final HashMap<String,Integer> nameMap;
    private double[] PIDCoefficients;

    public LivePIDTuner(String name, double[] defaultPID, Consumer<double[]> PIDSetter){
        String[] NTNames = new String[PID_FIELD_NAMES.length];
        PIDCoefficients = defaultPID;
        nameMap = new HashMap<>();

        for(int i=0;i<PID_FIELD_NAMES.length;i++){
            String NTName = TUNER_TABLE_PREFIX+name+PID_FIELD_NAMES[i];
            NTNames[i] = NTName;
            nameMap.put(NTName, i);
            NT_INST.getDoubleTopic(NTName).publish(PubSubOption.keepDuplicates(true)).set(
                i>=defaultPID.length ? 0 : defaultPID[i]
            );
        }

        subscriber = new MultiSubscriber(NT_INST, NTNames);
        poller = new NetworkTableListenerPoller(NT_INST);
        poller.addListener(subscriber, EnumSet.of(NetworkTableEvent.Kind.kValueAll));
        this.PIDSetter = PIDSetter; 

        INST_LIST.add(this);
    }

    public void instPeriodic(){
        boolean modified = false;
        NetworkTableEvent[] events = poller.readQueue();
        for(NetworkTableEvent event:events){
            Integer ind = nameMap.get(event.topicInfo.name);
            if(ind != null){
                double newValue = event.valueData.value.getDouble();
                if(newValue != PIDCoefficients[ind]) {
                    PIDCoefficients[ind] = newValue;
                    modified = true;
                }
            }
        }
        if(modified) PIDSetter.accept(PIDCoefficients);
    }

    public static void globalPeriodic(){
        for(LivePIDTuner inst:INST_LIST) inst.instPeriodic();
    }
}
