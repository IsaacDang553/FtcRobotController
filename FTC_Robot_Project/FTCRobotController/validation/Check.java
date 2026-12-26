import org.firstinspires.ftc.teamcode.advanced.*;
public class Check {
 public static void main(String[] args){
  double[][] plants={{431.33,1.238,2.523},{420.714,1.0632,2.674},{465.742,1.41284,2.7846},{370.63,4.57653-1500/370.63,2.4355},{419.724,1.1015,2.6006},{491.03136,1.916764,2.516707},{508.14125,2.076029,2.463594}};
  int checks=0;
  for(double trim:new double[]{-.10,0,.10}){
   int cases=0,passed=0,guard=0;
   for(double battery:new double[]{11.7,12.1,12.5,13.2})for(double[] p:plants)for(double dt:new double[]{.04,.05,.065}){
    AdaptiveFeedforwardPI c=new AdaptiveFeedforwardPI(trim);double rpm=0,filter=0,stable=0,last=0;boolean hit=false;
    for(double t=0;t<12-1e-9;t+=dt){double u=c.update(2250,filter,battery,dt);
     if(!Double.isFinite(u)||u<0||u>.56+1e-8||u*battery>6.65+1e-6||u*battery-last>6*dt+1e-7)throw new AssertionError("bound");checks++;last=u*battery;
     double eq=p[0]*Math.max(0,u*battery-p[1]);rpm=eq+(rpm-eq)*Math.exp(-dt/p[2]);double q=60/28.0/dt,raw=Math.round(rpm/q)*q;
     filter+=(raw-filter)*(1-Math.exp(-dt/.12));stable=(Math.abs(filter-2250)<=60&&Math.abs(raw-2250)<=100)?stable+dt:0;
     if(raw>=2350){hit=true;break;}
    }cases++;if(hit)guard++;else if(stable>=.5)passed++;
   }System.out.printf("trim %.2f: %d/%d stable, %d simulated RPM guard trips%n",trim,passed,cases,guard);
  }
  for(double trim:new double[]{-.1,0,.1})for(double volts:new double[]{6.3,6.45,6.55,6.65})for(boolean ready:new boolean[]{false,true}){
    FeedforwardTrialLearner l=new FeedforwardTrialLearner();for(int i=0;i<19;i++)l.observe(11+.05*i,2250,2250,volts/13,13,ready);
    if(l.nextTrim(trim,false)!=trim)throw new AssertionError("failed run changed trim");checks++;
    if((!ready||volts>=6.61)&&l.nextTrim(trim,true)!=trim)throw new AssertionError("bad sample changed trim");checks++;
    if(Math.abs(l.nextTrim(trim,true))>.1)throw new AssertionError("trim limit");checks++;
    if(ready&&volts<6.61&&Math.abs(volts-AdaptiveFeedforwardPI.feedforward(2250))<=.25&&!l.eligible())throw new AssertionError("valid sample rejected");checks++;
  }
  System.out.println(checks+" numerical bounds/learning checks passed");
 }
}
