import org.firstinspires.ftc.teamcode.advanced.HomeShotSequence;
import org.firstinspires.ftc.teamcode.advanced.HomeShotInput;
public class ThreeBallCheck {
 static int checks; static void check(boolean c){checks++;if(!c)throw new AssertionError("check "+checks);}
 static HomeShotSequence s; static int tick;
 static double step(boolean a){return step(a,2250,2250,true,true);}
 static double step(boolean a,double r,double f,boolean safe,boolean staged){return s.step(tick++*.05,r,f,safe,staged,false,a);}
 static void init(int cap){s=new HomeShotSequence(cap,20.5,60,3,true);tick=0;}
 static void start(boolean held){while(step(held)==0){check(!s.terminal()&&tick<400);if(!held)throw new AssertionError();}s.acknowledgeOn((tick-1)*.05);}
 public static void main(String[] args){
  for(int cap=50;cap<=3000;cap+=50){
   init(cap);check(!s.observe(true));check(!s.observe(false));
   start(true);check(s.started()==1);check(s.observe(false));check(s.misses()==1);check(step(false)==0);
   for(int k=0;k<15;k++)check(step(false)==0);check(!s.terminal());
   for(int ball=1;ball<=3;ball++){
    start(true);check(s.observe(true));check(s.exits()==ball);check(step(false)==0);
    if(ball<3){for(int k=0;k<15;k++)check(step(false)==0);check(!s.terminal());}
   }
   while(!s.terminal()){check(step(true)==0);check(tick<400);}check(s.state()==HomeShotSequence.State.COMPLETE);check(s.started()==4&&s.completed()==4);check(!s.observe(true));
   init(cap);start(true);int n=0;while(step(true)>0){check(n++<65);}check(s.completed()==1);for(int k=0;k<30;k++){check(step(true)==0);check(s.started()==1&&!s.terminal());}check(step(false)==0);start(true);check(s.started()==2);
  }
  init(1000);start(true);check(step(true,1490,1490,true,true)==0);check(s.terminal());
  init(1000);start(true);check(step(true,2250,2250,false,true)==0);check(s.terminal());
  init(1000);for(int k=0;k<30;k++)check(step(true,2250,2250,true,false)==0);check(s.started()==0);
  init(1000);while(!s.terminal())check(step(false)==0);check(s.state()==HomeShotSequence.State.ABORT);
  init(3000);start(true);check(s.observe(true));check(s.observe(true));check(s.observe(true));check(!s.observe(true));check(step(true)==0);while(!s.terminal())check(step(true)==0);check(s.started()==1&&s.exits()==3);
  HomeShotInput toggle=new HomeShotInput(true);check(toggle.update(true));check(toggle.update(false));check(!toggle.update(true));check(!toggle.update(false));
  System.out.println(checks+" scheduler/toggle/observation assertions passed");
 }
}
