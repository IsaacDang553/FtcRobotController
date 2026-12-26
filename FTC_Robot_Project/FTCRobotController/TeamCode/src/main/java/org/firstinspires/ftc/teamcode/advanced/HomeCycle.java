package org.firstinspires.ftc.teamcode.advanced;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.util.List;

/** Local to this stationary OpMode. The FTC 12 bulk packet includes encoders, not ADC currents. */
final class HomeCycle implements AutoCloseable {
    static final double PERIOD=.065;
    // Round up the largest of the 20 recorded V10.3.8 transfer writes (8.534 ms).
    static final double OFF_LEAD=.009;

    static long sleepMs(double work,double sessionLeft,double feedLeft){
        double budget=Math.min(sessionLeft,feedLeft-OFF_LEAD);
        if(budget<=0)return 0;
        double pacing=Math.max(.001,Math.min(.045,PERIOD-work));
        // Do not wake a fraction early and accidentally begin another full read pass.
        return Math.max(1,(long)Math.ceil(1000*Math.min(pacing,budget)));
    }

    private final List<LynxModule> hubs;
    private final LynxModule.BulkCachingMode[] saved;
    private int changed;
    HomeCycle(HardwareMap map){
        hubs=map.getAll(LynxModule.class);
        saved=new LynxModule.BulkCachingMode[hubs.size()];
        for(int i=0;i<hubs.size();i++)saved[i]=hubs.get(i).getBulkCachingMode();
    }
    int count(){return hubs.size();}

    void open(){
        for(int i=0;i<hubs.size();i++){
            changed=i+1;
            hubs.get(i).setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
    }
    void snapshot(){
        for(LynxModule hub:hubs){
            // getBulkData clears the previous cache, issues a new transaction, then populates it.
            if(hub.getBulkCachingMode()!=LynxModule.BulkCachingMode.MANUAL||hub.getBulkData().isFake())
                throw new IllegalStateException("Missing fresh bulk data from module "+hub.getModuleAddress());
        }
    }
    @Override public void close(){
        RuntimeException failure=null;
        while(changed>0){
            int i=--changed;
            try{hubs.get(i).clearBulkCache();}catch(RuntimeException e){failure=e;}
            try{hubs.get(i).setBulkCachingMode(saved[i]);}catch(RuntimeException e){failure=e;}
        }
        if(failure!=null)throw failure;
    }
}
