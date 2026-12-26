package org.firstinspires.ftc.teamcode.advanced;
public class ProgressCheck {
 public static void main(String[] args){
  int checks=0;
  for(int seq=0;seq<4096;seq++){
   CompetitionTargetLab.Progress p=new CompetitionTargetLab.Progress(); int n=0;
   for(int i=0;i<4;i++){
    int b=(seq>>(3*i))&7;
    p.record((b&1)!=0,(b&2)!=0,(b&4)!=0);
    if(b==7&&n<4)n++;
    if(p.count()!=n||p.index()!=Math.min(n,3)||p.done()!=(n==4))throw new AssertionError();
    checks++;
   }
  }
  System.out.println(checks+" progression assertions passed");
 }
}
