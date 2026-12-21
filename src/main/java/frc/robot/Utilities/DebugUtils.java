package frc.robot.Utilities;

public class DebugUtils {
    public static String getCaller(){
        StackWalker walker = StackWalker.getInstance();
        String caller = walker.walk(frames -> frames.skip(2).findFirst().map(frame->frame.getClassName()+"."+frame.getMethodName()).orElse("Unknown"));
        return caller;
    }
}
