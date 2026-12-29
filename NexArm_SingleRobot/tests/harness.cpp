// Native test only. The same controller, arm and motor sources run against stubs.
#include <cassert>
#include <sstream>
#include "system_task_handle.cpp"
uint32_t nowMs=5000;
HardwareSerial Serial,Serial1;
FakeWiFi WiFi;
TwoWire wire;
bool userKey=false;
void HW_Board::begin(){motor.begin(wire,21,22);mecanum.begin(&motor);}
void Button_t::update(){}
bool Button_t::is_clicked(uint8_t id){return id==1 && userKey;}
void Buzzer_t::update(){}
bool Buzzer_t::set(uint32_t,uint32_t,uint16_t,uint16_t){return true;}
int Bat_t::get_voltage(){return 12340;}
void Bat_t::update(){}
void OLED_t::show_status(float,float,float,float,float,float){}
void tick(uint32_t dt){
 nowMs+=dt;
 update_chassis_safety();
 update_go_pending();
}
void feedback(int x,int y,int z,int pitch10=0,int roll=0,int claw=0,int cmd=CMD_GET_CUR_COORDS){
 int16_t data[6]={(int16_t)x,(int16_t)y,(int16_t)z,(int16_t)pitch10,(int16_t)roll,(int16_t)claw};
 CommProtocol_t tx{};
 auto n=tx.tx_packet_complete(0x5A,cmd,(uint8_t*)data,sizeof(data));
 at32_protocol.parsing((uint8_t*)&tx.tx_packet,n);
}
void request(std::string c,std::string client="tab1",std::string rev="",std::string stamp="",int verb=HTTP_POST){
 web.fields.clear(); web.version="";web.verb=verb;
 web.fields["client"]=client;
 web.fields["c"]=c;
 web.fields["rev"]=rev.empty()?std::to_string(revision):rev;
 web.fields["stamp"]=stamp.empty()?std::to_string(nowMs):stamp;
 if(c=="STATUS")web_status();else web_cmd();
}
void ok(std::string c){
 request(c);
 if(web.status!=200)std::cerr<<c<<" "<<web.result<<std::endl;
 assert(web.status==200);
}
void reject(std::string c){request(c);assert(web.status>=400);}
void init(){
 servo.begin(Serial1,1000000,16,17);arm.begin();arm.limit_x_max=480;
 at32_protocol.begin();at32_protocol.register_success_callback(at32_packet_callback);
 assert(stop_chassis());
}
void tests(){
 assert(!report_fresh());
 reject("jog 5 0 0");reject("claw 60");
 feedback(200,0,200,0,0,0,CMD_IKINE_RESULT_GET);assert(!report_fresh());
 feedback(200,0,200);assert(report_fresh());
 for(auto c:{"where","by","pos","?","help"})ok(c);
 for(auto c:{"go nan 17","go 1 typo","arm 205,,200,30","go 36 20","go 14 -1","arm 99 0 200","arm 200 0 200 0 91","claw 61",
  "arm 200 0 200 0 0 0 -1","left 30 0","right 30 10001","drive 0 30 0","drive 0 101 0 100",
  "by -1","by inf","jog 1 2","go 15 20 25","arm 1 2 3 4 5 6 7 8","hold 1.5 0 0","keep",""})reject(c);
 assert(!driving&&!arm_busy());
 request("go 15 20","tab1","","",HTTP_GET);assert(web.status==409);
 request("go 15 20","tab1","","1");assert(web.status==409);
 ok("by 19.7");ok("go 15 20");assert(!driving&&cmd_x==277&&cmd_y==3&&cmd_z==128);
 assert(!report_fresh()&&reported.x==200);
 auto packet=Serial1.packet;
 assert(packet.size()==20&&packet[4]==CMD_COORDINATE_SET&&packet[7]==21&&packet[8]==1&&packet[9]==3&&packet[11]==128);
 reject("home");tick(1500);reject("jog 5 0 0");
 feedback(276,2,128,-205,2,10);ok("jog 5 0 0");assert(cmd_x==281&&cmd_pitch==-20.5f);
 tick(500);feedback(279,2,128,-205,2,10);ok("claw 60");assert(cmd_x==279&&cmd_claw==60);
 tick(800);ok("home");assert(cmd_claw==0&&cmd_x==200);tick(1500);
 ok("arm 250 0 120 -20");assert(cmd_pitch==-20);tick(1500);
 ok("go 15 43.8");assert(go_pending&&driving&&drive_stop_at_ms-nowMs==1000);
 assert(wire.data==std::vector<uint8_t>({0x33,30,226,226,30}));
 reject("jog 1 0 0");reject("by 14");reject("right 30 100");
 tick(1000);assert(!driving&&go_pending);request("STATUS");tick(299);assert(cmd_x==250);
 tick(1);assert(!go_pending&&cmd_x==277&&cmd_y==0);tick(1500);
 ok("go 16 19.7");tick(1000);ok("stop");tick(310);assert(!go_pending&&cmd_x==277);
 ok("by 19.7");ok("go 12 25");tick(220);request("STATUS","tab2");tick(400);
 assert(go_pending&&cmd_x==277);tick(885);assert(!go_pending&&cmd_x==277);
 ok("go 12 100");tick(1100);request("STATUS","tab2");tick(405);
 assert(!driving&&!go_pending);tick(350);assert(cmd_x==277);
 ok("by 19.7");ok("go 12 49.825");tick(1250);tick(250);assert(!go_pending&&cmd_x==277);
 ok("left 30 500");tick(500);float prev=by_mm;ok("right 30 500");tick(500);assert(fabs(by_mm-prev-120.5)<.01);
 ok("drive 20 0 0 100");assert(!by_tracked);tick(100);reject("go 10 50");ok("by 19.7");
 auto old=std::to_string(revision);ok("stop");request("hold 0 30 0","tab1",old);assert(web.status==409&&!driving);
 ok("hold 0 30 0");tick(300);request("keep","tab2");assert(web.status==422);
 ok("keep");tick(400);assert(driving);tick(150);assert(!driving);reject("keep");
 ok("hold 0 -30 0");for(int i=0;i<49;++i){tick(200);ok("keep");}tick(200);assert(!driving);
 ok("hold 0 30 0");tick(120);userKey=true;system_loop_handler();userKey=false;
 assert(!driving&&cmd_x==277&&!arm_busy());reject("keep");
 wire.fail=true;reject("go 10 50");assert(!go_pending&&!driving&&stop_failed&&!by_tracked);
 wire.fail=false;tick(120);assert(!stop_failed);ok("by 19.7");ok("go 12 43.8");wire.fail=true;tick(1000);
 assert(stop_failed&&!go_pending&&!by_tracked);wire.fail=false;tick(300);assert(cmd_x==277);
 Serial.incoming="go 15 20"+std::string(100,' ')+"\n";read_serial_commands();assert(cmd_x==277);
 Serial.incoming="by 19.7\nleft 30 2000\n";read_serial_commands();tick(1600);assert(driving);tick(400);assert(!driving);
 nowMs=0xffffff00u;ok("right 30 500");tick(480);assert(driving);tick(20);assert(!driving);
 std::cout<<"PASS: input, arm and wheel packets, feedback, GO, cancellation, tracking, loss, hold, I2C faults, rollover\n";
}
int main(int argc,char**){
 init();if(argc==1){tests();return 0;}
 std::string line;
 while(std::getline(std::cin,line)){
   std::istringstream in(line); uint32_t dt=0; std::string client,rev,stamp,c;
   in>>dt>>client>>rev>>stamp;std::getline(in>>std::ws,c);
   for(;dt>10;dt-=10)tick(10);
   tick(dt);
   if(!arm_busy())feedback(cmd_x,cmd_y,cmd_z,lroundf(10*cmd_pitch),cmd_roll,cmd_claw);
   request(c,client,rev,stamp);
   std::replace(web.result.begin(),web.result.end(),'\n','|');
   std::cout<<web.status<<" "<<revision<<" "<<web.result<<std::endl;
 }
}
