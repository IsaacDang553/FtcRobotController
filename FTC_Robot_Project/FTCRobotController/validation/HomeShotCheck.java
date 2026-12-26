import org.firstinspires.ftc.teamcode.advanced.HomeShotInput;
import org.firstinspires.ftc.teamcode.advanced.HomeShotSequence;
public class HomeShotCheck {
 static int checks=0;static void check(boolean b){checks++;if(!b)throw new AssertionError("check "+checks);}
 public static void main(String[] args){
  for(int cap=50;cap<=3000;cap+=50)for(int start=0;start<=20;start++)for(int release=1;release<=20;release++){
   HomeShotSequence s=new HomeShotSequence(cap,20.5,60,1,true);boolean on=false;double applied=-1;int starts=0;
   for(int k=0;k<250&&!s.terminal();k++){
    double t=k*.05;boolean held=k>=start&&(applied<0||t<applied+release*.05-1e-9);double power=s.step(t,2250,2250,true,true,k==start,held);
    check(power==0||power==1);if(power==1){check(held&&t>=.5);if(!on){applied=t;s.acknowledgeOn(t);on=true;starts++;}else check(t-applied<cap/1000.0+1e-8);}else if(on)on=false;
   }
   check(starts==1&&s.completed()==1&&s.state()==HomeShotSequence.State.COMPLETE);
  }
  for(int mask=0;mask<65536;mask++){HomeShotInput s=new HomeShotInput(true);boolean prev=true,expected=true;for(int i=0;i<16;i++){boolean rb=(mask&(1<<i))!=0;if(rb&&!prev)expected=false;check(s.update(rb)==expected);prev=rb;}}
  for(int ms=-10;ms<=3010;ms++){check(HomeShotInput.validCap(ms)==(ms>=50&&ms<=3000));check(HomeShotInput.adjust(ms,250)>=50&&HomeShotInput.adjust(ms,250)<=3000);}
  HomeShotSequence s=new HomeShotSequence(3000,20.5,60,1,true);for(int k=0;k<30;k++)check(s.step(k*.05,2250,2250,true,false,false,true)==0);check(s.started()==0);
  s=new HomeShotSequence(1000,20.5,60,1,true);for(int k=0;k<10;k++)check(s.step(k*.05,2250,2250,true,true,false,false)==0);check(s.step(.5,2250,2250,true,true,false,true)==1);s.acknowledgeOn(.5);check(s.step(.55,1490,1490,true,true,false,true)==0);check(s.state()==HomeShotSequence.State.ABORT);
  s=new HomeShotSequence(1000,20.5,60,1,true);for(int k=0;k<10;k++)s.step(k*.05,2250,2250,true,true,false,false);check(s.step(.5,2250,2250,true,true,false,true)==1);s.acknowledgeOn(.5);check(s.step(.55,2250,2250,false,true,false,true)==0);check(s.terminal());
  check(HomeShotInput.normalStop("Operator RB off"));check(!HomeShotInput.normalStop("Guard: current"));check(!HomeShotInput.normalStop("Operator RB off; cleanup/log failure"));
  System.out.println(checks+" synthetic scheduler, toggle, duration, stop and readiness assertions passed");
 }
}
