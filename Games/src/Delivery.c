#include "Delivery.h"
#include "console.h"
#ifndef DELIVERY_AUDIO_DISABLED
#include "pwm.h"
#endif
#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdlib.h>

/* HAL inputs: POT1 is the Asteroid charging slider (10000 at rest).
 * Joystick X increases right, Y increases down. Override if needed. */
#ifndef DELIVERY_THROTTLE_POT
#define DELIVERY_THROTTLE_POT 1
#endif
#ifndef DELIVERY_GEAR_POT
#define DELIVERY_GEAR_POT 2
#endif
#ifndef DELIVERY_JOY_X
#define DELIVERY_JOY_X 3
#endif
#ifndef DELIVERY_JOY_Y
#define DELIVERY_JOY_Y 4
#endif
#ifndef DELIVERY_THROTTLE_INVERT
#define DELIVERY_THROTTLE_INVERT 1
#endif
#ifndef DELIVERY_GEAR_INVERT
#define DELIVERY_GEAR_INVERT 0
#endif
#ifndef DELIVERY_JOY_X_INVERT
#define DELIVERY_JOY_X_INVERT 0
#endif
#ifndef DELIVERY_JOY_Y_INVERT
#define DELIVERY_JOY_Y_INVERT 0
#endif

#define W 320
#define H 240
#define TOP 32
#define BOTTOM 216
#define PI 3.14159265358979323846f
#define STEP (1.0f/60.0f)
#ifndef DELIVERY_RENDER_MS
#define DELIVERY_RENDER_MS 33u
#endif
/* Physics uses world units; camera zoom changes only rendering. */
#ifndef DELIVERY_MAX_SPEED
#define DELIVERY_MAX_SPEED 105.0f
#endif
#ifndef DELIVERY_ORDER_SECONDS
#define DELIVERY_ORDER_SECONDS 60.0f
#endif
#ifndef DELIVERY_CAMERA_ZOOM
#define DELIVERY_CAMERA_ZOOM 2
#endif
/* World is larger than the LCD; leave room for two real traffic lanes. */
#define WORLD_W 424
#define WORLD_TOP 32
#define WORLD_BOTTOM 296
#define ROAD_HALF 24
#define LANE_OFFSET 12.0f
#define TURN_TRIM 22.0f
#define TRUCK_HALF_LENGTH 15.0f
#define TRUCK_HALF_WIDTH 6.0f
#define GEAR_HYSTERESIS .025f
#define COAST_DRAG_BASE 22.0f
#define COAST_DRAG_SPEED 0.65f
/* Bicycle-model steering: no rotation without movement. */
#define STEER_MAX (40.0f*PI/180.0f)
#define STEER_RATE 5.0f
#define YAW_RATE_MAX 3.8f
#define WHEELBASE 10.0f
#define GOAL_RADIUS 13.0f
#define TRUCK_SIGNAL_LEAD 1.5f
#define TRUCK_SIGNAL_HALF_PERIOD .30f
/* Traffic reacts to predicted contact, not just proximity. World px/s units. */
#define TRUCK_BRAKE_DECEL 22.0f
#define TRUCK_ACCEL 10.0f
#define TRUCK_LOOKAHEAD 1.4f
#define TRUCK_PREDICT_STEP .10f
#define TRUCK_PREDICT_MARGIN 3.0f
#define TRUCK_PREVIEW_MIN_SPEED 12.0f
#define TRUCK_BRAKE_HOLD .35f
#define TRUCK_HONK_COOLDOWN 1.6f
#define TRUCK_HONK_GLOBAL_COOLDOWN .55f
#define TRUCK_HONK_DISPLAY .55f
#define BRAKE_DECEL 340.0f
#define CRASH_SPEED 65.0f
/* Haptic tuning: duty in percent, pulse duration in milliseconds. */
/* Gentle continuous engine rumble; tune for the actual motor. */
#ifndef DELIVERY_VIB_IDLE
#define DELIVERY_VIB_IDLE 15u
#endif
#ifndef DELIVERY_VIB_MAX
#define DELIVERY_VIB_MAX 35u
#endif
#define DELIVERY_VIB_BUMP_SPEED 12.0f
#define CAR_R 8.0f
#define MAX_TRUCKS 5
#define N 12
#define E 17
#define SITE_COUNT 12
#define INF 1.0e9f
#define RGB(r,g,b) ((uint16_t)((((r)&248)<<8)|(((g)&252)<<3)|((b)>>3)))
#define GRASS RGB(155,191,118)
#define ROAD RGB(76,83,87)
#define CURB RGB(195,195,173)
#define DASH RGB(225,208,161)
#define DARK RGB(34,54,57)
#define WHITE RGB(248,249,241)
#define GOLD RGB(255,215,83)
#define RED RGB(248,66,57)
#define BLACK RGB(25,35,40)
#define GREEN RGB(104,174,92)
#define BLUE RGB(118,190,222)
#define AMBER RGB(255,165,24)

typedef struct { float x,y; } Vec;
typedef struct { int a,b; } Edge;
typedef struct { float x,y,w,h; } Rect;
typedef struct { const char *name,*label; bool restaurant; int edge; float t; Rect building; } Site;
typedef struct { float x,y,angle,speed,invuln; } Car;
typedef struct {
    bool active; int from,to; float t,speed; int next; bool turning;
    float cruise_speed, brake_hold, honk_cooldown, honk_display, signal_clock;
    bool braking, signal_armed;
} Truck;
typedef struct { Vec p; float angle; } TruckPose;
typedef enum { GEAR_R, GEAR_1, GEAR_2, GEAR_3 } Gear;
typedef enum { MENU, CONTROLS, GAME, GAMEOVER } Screen;
typedef enum { WAITING, PICKUP, DELIVER } Order;
typedef struct { int edge; float t; Vec p; } Projection;
typedef struct { Vec p[N+4]; int count; float distance; } Route;

static const Vec nodes[N] = {
    {32,60},{152,60},{272,60},{392,60},
    {32,164},{152,164},{272,164},{392,164},
    {32,268},{152,268},{272,268},{392,268}
};
static const Edge edges[E] = {
    {0,1},{1,2},{2,3},{4,5},{5,6},{6,7},{8,9},{9,10},{10,11},
    {0,4},{1,5},{2,6},{3,7},{4,8},{5,9},{6,10},{7,11}
};
/* Every destination is an actual point on the road, beside its building. */
static const Site sites[SITE_COUNT] = {
    {"McDorito","MCD",true,0,.36f,{60,88,64,17}},
    {"120W","120W",false,3,.65f,{60,119,64,17}},
    {"Pizza Byte","PZZA",true,1,.36f,{180,88,64,17}},
    {"122W","122W",false,4,.65f,{180,119,64,17}},
    {"124W","124W",false,2,.36f,{300,88,64,17}},
    {"126W","126W",false,5,.65f,{300,119,64,17}},
    {"128W","128W",false,3,.36f,{60,192,64,17}},
    {"130W","130W",false,6,.65f,{60,223,64,17}},
    {"Taco Port","TACO",true,4,.36f,{180,192,64,17}},
    {"132W","132W",false,7,.65f,{180,223,64,17}},
    {"134W","134W",false,5,.36f,{300,192,64,17}},
    {"136W","136W",false,8,.65f,{300,223,64,17}}
};
static Screen screen;
static Order order;
static Car car;
static Truck trucks[MAX_TRUCKS];
static Route route;
static int pickup,customer,lives,score,deliveries,tips,high_score,next_life;
static float remaining,allowance,wait_time,spawn_time,route_time,notice_time,honk_time;
static Gear gear;
static float steering_angle, traffic_honk_cooldown;
static bool braking;
static const char *notice;
static uint32_t rng=0x349bc231u,last_ms,last_render;
static float accumulator;
static unsigned prev_buttons;
static bool paused,dirty;

static float clampf(float a,float lo,float hi){ return a<lo?lo:(a>hi?hi:a); }
static float dist(Vec a,Vec b){float x=a.x-b.x,y=a.y-b.y;return sqrtf(x*x+y*y);}
static Vec lerp(Vec a,Vec b,float t){return (Vec){a.x+(b.x-a.x)*t,a.y+(b.y-a.y)*t};}
static Vec car_pos(void){return (Vec){car.x,car.y};}
static uint32_t random_u(void){rng^=rng<<13;rng^=rng>>17;rng^=rng<<5;return rng;}
static int random_n(int n){return (int)(random_u()%(uint32_t)n);}
static float rand01(void){return (float)(random_u()&0xffffu)/65535.0f;}
static float edge_len(int e){return dist(nodes[edges[e].a],nodes[edges[e].b]);}
static Vec site_pos(int i){return lerp(nodes[edges[sites[i].edge].a],nodes[edges[sites[i].edge].b],sites[i].t);}
static Projection project(Vec p){
    Projection best={0,0,nodes[0]};float dmin=INF;
    for(int e=0;e<E;e++){
        Vec a=nodes[edges[e].a],b=nodes[edges[e].b];float dx=b.x-a.x,dy=b.y-a.y;
        float t=clampf(((p.x-a.x)*dx+(p.y-a.y)*dy)/(dx*dx+dy*dy),0,1);
        Vec q=lerp(a,b,t);float d=dist(p,q);
        if(d<dmin){dmin=d;best=(Projection){e,t,q};}
    }return best;
}
/* Dijkstra with two virtual endpoints represented by edge offsets. */
static Route find_route(Vec start,int goal){
    Projection s=project(start);int ge=sites[goal].edge;float gt=sites[goal].t;
    Vec end=site_pos(goal);float d[N];int prev[N];bool used[N]={0};
    for(int i=0;i<N;i++){d[i]=INF;prev[i]=-1;}
    Edge se=edges[s.edge],de=edges[ge];float sl=edge_len(s.edge),gl=edge_len(ge);
    d[se.a]=s.t*sl;d[se.b]=(1-s.t)*sl;
    for(int k=0;k<N;k++){
        int u=-1;for(int i=0;i<N;i++)if(!used[i]&&(u<0||d[i]<d[u]))u=i;
        if(u<0||d[u]>=INF)break;
        used[u]=true;
        for(int e=0;e<E;e++){
            int v=edges[e].a==u?edges[e].b:edges[e].b==u?edges[e].a:-1;
            if(v>=0&&!used[v]){float nd=d[u]+edge_len(e);if(nd<d[v]){d[v]=nd;prev[v]=u;}}
        }
    }
    float da=d[de.a]+gt*gl,db=d[de.b]+(1-gt)*gl;
    int u=da<=db?de.a:de.b;float best=da<=db?da:db;
    Route r={0};r.p[r.count++]=start;r.p[r.count++]=s.p;
    if(s.edge==ge&&fabsf(s.t-gt)*sl<=best){best=fabsf(s.t-gt)*sl;}
    else {int rev[N],n=0;while(u>=0&&n<N){rev[n++]=u;u=prev[u];}while(n)r.p[r.count++]=nodes[rev[--n]];}
    r.p[r.count++]=end;r.distance=best+dist(start,s.p);return r;
}
/* Right-hand lane in screen coordinates: right of (dx,dy) is (-dy,dx).
 * Trim each edge at intersections, then join lanes with tangent quarter arcs.
 * The same pose drives both rendering and oriented collision detection. */
static Vec direction(int a,int b){
    Vec d={nodes[b].x-nodes[a].x,nodes[b].y-nodes[a].y};
    float len=sqrtf(d.x*d.x+d.y*d.y);
    return (Vec){d.x/len,d.y/len};
}
static Vec lane_point(Vec n,Vec d,float along){
    return (Vec){n.x+d.x*along-d.y*LANE_OFFSET,n.y+d.y*along+d.x*LANE_OFFSET};
}
static float turn_cross(const Truck *t){
    Vec d=direction(t->from,t->to),e=direction(t->to,t->next);
    return d.x*e.y-d.y*e.x;
}
static float truck_path_length(const Truck *t){
    if(!t->turning)return dist(nodes[t->from],nodes[t->to])-2*TURN_TRIM;
    float cross=turn_cross(t);
    return fabsf(cross)<.5f?2*TURN_TRIM:(TURN_TRIM-cross*LANE_OFFSET)*PI*.5f;
}
static TruckPose truck_pose(const Truck *t){
    Vec d=direction(t->from,t->to);
    float angle=atan2f(d.y,d.x);
    if(!t->turning){
        Vec a=lane_point(nodes[t->from],d,TURN_TRIM),b=lane_point(nodes[t->to],d,-TURN_TRIM);
        return (TruckPose){lerp(a,b,t->t),angle};
    }
    Vec p=lane_point(nodes[t->to],d,-TURN_TRIM);
    float cross=turn_cross(t);
    if(fabsf(cross)<.5f){
        return (TruckPose){(Vec){p.x+d.x*2*TURN_TRIM*t->t,p.y+d.y*2*TURN_TRIM*t->t},angle};
    }
    float theta=t->t*PI*.5f,r=TURN_TRIM-cross*LANE_OFFSET;
    float forward=r*sinf(theta),side=cross*r*(1-cosf(theta));
    return (TruckPose){(Vec){p.x+d.x*forward-d.y*side,p.y+d.y*forward+d.x*side},angle+cross*theta};
}
static Vec truck_pos(const Truck *t){return truck_pose(t).p;}
static bool solid(float x,float y){
    if(x<CAR_R||x>WORLD_W-1-CAR_R||y<WORLD_TOP+CAR_R||y>WORLD_BOTTOM-1-CAR_R)return true;
    for(int i=0;i<SITE_COUNT;i++){
        Rect b=sites[i].building;float dx=x-clampf(x,b.x,b.x+b.w),dy=y-clampf(y,b.y,b.y+b.h);
        if(dx*dx+dy*dy<CAR_R*CAR_R)return true;
    }return false;
}
static bool near_truck(Vec p,float r){for(int i=0;i<MAX_TRUCKS;i++)if(trucks[i].active&&dist(p,truck_pos(&trucks[i]))<r)return true;return false;}
static void respawn(void){
    Vec old=car_pos(),best=nodes[5];float dmin=INF;int best_e=4;
    for(int e=0;e<E;e++)for(int j=0;j<=4;j++){
        Vec p=lerp(nodes[edges[e].a],nodes[edges[e].b],j*.25f);float d=dist(old,p);
        if(d<dmin&&!solid(p.x,p.y)&&!near_truck(p,34)){best=p;dmin=d;best_e=e;}
    }
    Vec a=nodes[edges[best_e].a],b=nodes[edges[best_e].b];
    car=(Car){best.x,best.y,atan2f(b.y-a.y,b.x-a.x),0,3.0f};
    route_time=0;steering_angle=0;
}
/* Reuse the existing PWM driver's four independent pulse slots. Its global
 * idle/effects preferences and dual-motor output remain authoritative. */
#if !defined(DELIVERY_AUDIO_DISABLED) && !defined(DELIVERY_VIBRATION_DISABLED)
#define delivery_vibrate(event,duty,ms) vibration_play((event),(duty),(ms))
static uint8_t delivery_vib_duty;
static void delivery_vibration_stop(void){
    vibration_stop();delivery_vib_duty=0;
}
static void drive_vibration(bool active,float throttle){
    uint8_t duty=0;
    if(active){
        /* Gas pedal controls the rumble directly, even at zero speed.
         * Releasing gas or braking returns to the soft idle baseline. */
        float load=braking?0:clampf(throttle,0,1);
        /* Ease-out: stronger feedback at ordinary pedal positions, with
         * the same idle and full-throttle limits. */
        float remaining_load=1.0f-load;
        load=1.0f-remaining_load*remaining_load*remaining_load;
        duty=(uint8_t)lroundf(DELIVERY_VIB_IDLE+
                            (DELIVERY_VIB_MAX-DELIVERY_VIB_IDLE)*load);
    }
    if(duty!=delivery_vib_duty){vibration_set_idle(duty);delivery_vib_duty=duty;}
}
#else
#define delivery_vibrate(event,duty,ms) ((void)(duty),(void)(ms))
static void delivery_vibration_stop(void){}
static void drive_vibration(bool active,float throttle){(void)active;(void)throttle;}
#endif

static void message(const char *s){notice=s;notice_time=1.8f;}
static void lose_life(const char *why,uint8_t duty,uint32_t ms){
    if(lives<=0)return;
    --lives;message(why);
    /* A final-life loss gets a stronger pulse; let it finish on GAMEOVER. */
    delivery_vibrate(VIB_DAMAGE,lives==0?100u:duty,lives==0?500u:ms);
#ifndef DELIVERY_AUDIO_DISABLED
    if(lives==0)audio_play_death();else audio_play_hit();
#endif
    if(lives==0){if(score>high_score)high_score=score;screen=GAMEOVER;dirty=true;return;}respawn();
}
static void new_wait(void){order=WAITING;wait_time=2+2*rand01();remaining=0;route.count=0;}
static void give_order(void){
    static const int restaurants[]={0,2,8};
    pickup=restaurants[random_n(3)];do{customer=random_n(SITE_COUNT);}while(sites[customer].restaurant);
    Route a=find_route(car_pos(),pickup);
    allowance=DELIVERY_ORDER_SECONDS;
    remaining=allowance;order=PICKUP;route=a;route_time=0;message("NEW ORDER!");
    delivery_vibrate(VIB_LAUNCH,35u,100u);
}
static void finish_order(void){
    int tip=(int)(100.0f*clampf((remaining/allowance-.15f)/.55f,0,1)+.5f);
    score+=100+tip;tips+=tip;deliveries++;
    bool extra=false;while(score>=next_life){if(lives<5){lives++;extra=true;}next_life+=1000;}
    if(score>high_score)high_score=score;
    delivery_vibrate(VIB_EXPLOSION,extra?90u:70u,extra?300u:180u);
    message(extra?"EXTRA LIFE!":tip>0?"DELIVERED + TIP!":"DELIVERED!");new_wait();
}
static void update_order(float dt){
    if(order==WAITING){wait_time-=dt;if(wait_time<=0)give_order();return;}
    remaining-=dt;
    if(remaining<=0){lose_life("ORDER EXPIRED!",60u,250u);new_wait();return;}
    int goal=order==PICKUP?pickup:customer;
    /* The car's collision circle only needs to touch the destination.
     * No stopping, speed threshold, or dwell time. */
    if(dist(car_pos(),site_pos(goal))<=GOAL_RADIUS+CAR_R){
        if(order==PICKUP){order=DELIVER;route_time=0;message("ORDER PICKED UP!");delivery_vibrate(VIB_LAUNCH,50u,120u);}
        else{finish_order();return;}
    }
    route_time-=dt;
    if(route_time<=0){route=find_route(car_pos(),order==PICKUP?pickup:customer);route_time=.18f;}
}
static int choose_next(int u,int previous){
    int opts[4],n=0;
    for(int e=0;e<E;e++){
        int v=edges[e].a==u?edges[e].b:edges[e].b==u?edges[e].a:-1;
        if(v>=0&&v!=previous)opts[n++]=v;
    }
    return n?opts[random_n(n)]:-1;
}
/* Decide the next road when entering the current road, so the indicator
 * announces the actual turn rather than guessing at the intersection. */
static int plan_truck_next(int u,int previous){
    bool boundary=(u<4||u>=8||u%4==0||u%4==3);
    if(boundary&&random_n(5)==0)return -1;
    return choose_next(u,previous);
}
/* -1 = left, +1 = right (screen coordinates), 0 = no active signal.
 * A simulation-time clock keeps the blink steady even while braking/stopped. */
static int truck_signal(const Truck *t,bool *lit){
    *lit=false;
    if(t->next<0||!t->signal_armed)return 0;
    float cross=turn_cross(t);
    if(fabsf(cross)<.5f)return 0;
    *lit=((int)(t->signal_clock/TRUCK_SIGNAL_HALF_PERIOD)&1)==0;
    return cross>0?1:-1;
}
static void update_truck_signal(Truck *t,float dt){
    if(t->next<0||fabsf(turn_cross(t))<.5f){
        t->signal_armed=false;t->signal_clock=0;return;
    }
    if(!t->signal_armed){
        float left=(1-t->t)*truck_path_length(t);
        if(t->turning||left<=TRUCK_SIGNAL_LEAD*t->cruise_speed){
            t->signal_armed=true;t->signal_clock=0;
        }
    }else {
        t->signal_clock+=dt;
        if(t->signal_clock>=2*TRUCK_SIGNAL_HALF_PERIOD)
            t->signal_clock-=2*TRUCK_SIGNAL_HALF_PERIOD;
    }
}
static void spawn_truck(void){
    int slot=-1;for(int i=0;i<MAX_TRUCKS;i++)if(!trucks[i].active){slot=i;break;}if(slot<0)return;
    static const int gates[]={0,1,2,3,4,7,8,9,10,11};
    for(int tries=0;tries<24;tries++){
        int u=gates[random_n(10)],v=choose_next(u,-1);
        if(v<0)continue;
        float speed=25+rand01()*13+fminf(deliveries*.4f,12);
        Truck t={.active=true,.from=u,.to=v,.speed=speed,.next=-1,.cruise_speed=speed};
        Vec p=truck_pos(&t);
        if(dist(p,car_pos())<75||near_truck(p,42))continue;
        t.next=plan_truck_next(v,u);trucks[slot]=t;return;
    }
}
/* Advance the same lane geometry used by rendering and collision detection.
 * A preview never consumes RNG or chooses a turn that is not planned yet. */
static void advance_truck(Truck *t,float travel,bool preview){
    while(travel>0&&t->active){
        float len=truck_path_length(t),left=(1-t->t)*len;
        if(travel<left){t->t+=travel/len;break;}
        travel-=left;t->t=0;
        if(t->turning){
            t->from=t->to;t->to=t->next;t->turning=false;
            t->next=preview?-1:plan_truck_next(t->to,t->from);
            t->signal_armed=false;t->signal_clock=0;
        }else {
            if(t->next<0){t->active=false;break;}
            t->turning=true;
        }
    }
}
/* Circle vs oriented truck rectangle, shared by prediction and real impacts. */
static bool truck_contact(TruckPose pose,Vec p,float radius){
    float dx=p.x-pose.p.x,dy=p.y-pose.p.y,c=cosf(pose.angle),s=sinf(pose.angle);
    float x=c*dx+s*dy,y=-s*dx+c*dy;
    x-=clampf(x,-TRUCK_HALF_LENGTH,TRUCK_HALF_LENGTH);
    y-=clampf(y,-TRUCK_HALF_WIDTH,TRUCK_HALF_WIDTH);
    return x*x+y*y<radius*radius;
}
static bool truck_will_hit(const Truck *t){
    TruckPose pose=truck_pose(t);
    Vec p=car_pos();
    float dx=p.x-pose.p.x,dy=p.y-pose.p.y;
    float speed=fmaxf(t->speed,TRUCK_PREVIEW_MIN_SPEED);
    float reach=(speed+fabsf(car.speed))*TRUCK_LOOKAHEAD+
                TRUCK_HALF_LENGTH+CAR_R+TRUCK_PREDICT_MARGIN+3.0f;
    if(dx*dx+dy*dy>reach*reach)return false;
    /* Do not brake for a car approaching the rear of a straight truck. */
    if(!t->turning&&dx*cosf(pose.angle)+dy*sinf(pose.angle)<-TRUCK_HALF_LENGTH)
        return false;
    Vec velocity={cosf(car.angle)*car.speed,sinf(car.angle)*car.speed};
    Truck future=*t;
    /* Forecast the player's current velocity and the truck's planned path,
     * including the next intersection arc. A small margin buys reaction time. */
    for(float time=0;time<=TRUCK_LOOKAHEAD+.001f;time+=TRUCK_PREDICT_STEP){
        if(!future.active)break;
        Vec predicted={p.x+velocity.x*time,p.y+velocity.y*time};
        if(truck_contact(truck_pose(&future),predicted,CAR_R+TRUCK_PREDICT_MARGIN))return true;
        advance_truck(&future,speed*TRUCK_PREDICT_STEP,true);
    }
    return false;
}
static void truck_honk(Truck *t){
    t->honk_display=TRUCK_HONK_DISPLAY;
    t->honk_cooldown=TRUCK_HONK_COOLDOWN;
    if(traffic_honk_cooldown<=0){
        traffic_honk_cooldown=TRUCK_HONK_GLOBAL_COOLDOWN;
#if !defined(DELIVERY_AUDIO_DISABLED) && defined(PWM_DELIVERY_HORN_SFX)
        audio_delivery_honk();
#endif
    }
}
static void update_traffic(float dt){
    int active=0;for(int i=0;i<MAX_TRUCKS;i++)if(trucks[i].active)active++;
    int wanted=deliveries<5?1:deliveries<10?2:deliveries<20?3:deliveries<30?4:5;
    spawn_time-=dt;if(active<wanted&&spawn_time<=0){spawn_truck();spawn_time=1.5f+rand01()*2;}
    traffic_honk_cooldown=fmaxf(0,traffic_honk_cooldown-dt);
    for(int i=0;i<MAX_TRUCKS;i++){
        Truck *t=&trucks[i];if(!t->active)continue;
        t->honk_cooldown=fmaxf(0,t->honk_cooldown-dt);
        t->honk_display=fmaxf(0,t->honk_display-dt);
        bool danger=truck_will_hit(t);
        if(danger){
            t->brake_hold=TRUCK_BRAKE_HOLD;
            if(t->honk_cooldown<=0)truck_honk(t);
        }else t->brake_hold=fmaxf(0,t->brake_hold-dt);
        t->braking=t->brake_hold>0;
        /* A heavy truck cannot stop instantly. Once the lane clears, it
         * gradually returns to its own original cruise speed. */
        if(t->braking)t->speed=fmaxf(0,t->speed-TRUCK_BRAKE_DECEL*dt);
        else t->speed=fminf(t->cruise_speed,t->speed+TRUCK_ACCEL*dt);
        advance_truck(t,t->speed*dt,false);
        if(t->active)update_truck_signal(t,dt);
    }
}
static bool truck_hit(const Truck *t){
    return truck_contact(truck_pose(t),car_pos(),CAR_R);
}
static float gear_limit(Gear g){
    static const float ratios[]={.25f,.42f,.70f,1.0f};
    return DELIVERY_MAX_SPEED*ratios[g];
}
static Gear gear_from_pot(float value,Gear current){
    /* Hysteresis prevents ADC noise from rapidly shifting at the boundaries. */
    while(current<GEAR_3&&value>=.25f*(current+1)+GEAR_HYSTERESIS)current=(Gear)(current+1);
    while(current>GEAR_R&&value<.25f*current-GEAR_HYSTERESIS)current=(Gear)(current-1);
    return current;
}
static float approach(float value,float target,float amount){
    return value<target?fminf(value+amount,target):fmaxf(value-amount,target);
}
static float wrap_angle(float a){
    while(a>PI)a-=2*PI;
    while(a<-PI)a+=2*PI;
    return a;
}
static void drive_audio(bool active,float throttle,bool brake){
#ifndef DELIVERY_AUDIO_DISABLED
    float speed=fabsf(car.speed);
    float rpm=clampf(speed/gear_limit(gear),0,1);
    if(active&&!brake)rpm=fmaxf(rpm,throttle*.22f);
    uint8_t rev=(uint8_t)lroundf(rpm*255),load=(uint8_t)lroundf(clampf(throttle,0,1)*255);
    uint8_t skid=(uint8_t)lroundf(clampf(speed/DELIVERY_MAX_SPEED,0,1)*255);
#ifdef PWM_DELIVERY_DRIVE_SFX
    audio_delivery_set_drive(active,rev,brake?0:load,brake?skid:0);
#else
    /* Drop-in compatibility with existing PWM driver: repurpose the charge
     * oscillator for engine pitch, and a short cue for the brake. */
    static bool was_braking;
    audio_set_charge(active&&(speed>1||throttle>.06f)&&!brake,(uint8_t)(255-rev*3/4));
    bool now_braking=active&&brake&&skid>10;
    if(now_braking&&!was_braking)audio_foosball_bounce(skid);
    was_braking=now_braking;
    (void)load;
#endif
#else
    (void)active;(void)throttle;(void)brake;
#endif
}
static void physics(float dt,float throttle,bool brake,float joy_x,float joy_y){
    if(car.invuln>0)car.invuln=fmaxf(0,car.invuln-dt);
    if(honk_time>0)honk_time-=dt;
    if(notice_time>0)notice_time-=dt;
    int lives_before=lives;
    float v=car.speed,limit=gear_limit(gear),sign=gear==GEAR_R?-1.0f:1.0f;
    float mag=sqrtf(joy_x*joy_x+joy_y*joy_y),error=0;
    /* The stick still requests a world-space travel direction. Convert
     * heading error into a bounded front-wheel angle, not a direct yaw. */
    if(mag>.18f){
        bool reversing=v!=0?v<0:gear==GEAR_R;
        float target=atan2f(joy_y,joy_x)+(reversing?PI:0);
        error=wrap_angle(target-car.angle);
    }
    float drag=COAST_DRAG_BASE+COAST_DRAG_SPEED*fabsf(v);
    if(brake)v=approach(v,0,BRAKE_DECEL*dt);
    else if(v*sign<0){v=approach(v,0,240*dt);} /* no instantaneous reverse */
    else if(throttle>.06f){
        static const float accel[]={90,125,110,95};
        float target=sign*limit*throttle;
        if(mag>.18f)target*=1-.30f*fminf(fabsf(error)/(PI*.5f),1);
        v=approach(v,target,(fabsf(target)>fabsf(v)?accel[gear]:drag)*dt);
    }else v=approach(v,0,drag*dt);
    if(fabsf(v)<.1f)v=0;
    /* Speed-dependent steering lock limits high-speed yaw as well as the
     * physical wheel angle. Reverse changes the sign of the wheel command. */
    float lock=STEER_MAX;
    if(fabsf(v)>1)lock=fminf(lock,atanf(YAW_RATE_MAX*WHEELBASE/fabsf(v)));
    float motion_sign=v!=0?(v<0?-1.0f:1.0f):sign;
    float wanted=clampf(error*motion_sign,-lock,lock);
    steering_angle=clampf(approach(steering_angle,wanted,STEER_RATE*dt),-lock,lock);
    float yaw=v*tanf(steering_angle)/WHEELBASE*dt;
    /* Do not overshoot the requested heading near alignment. */
    if(mag>.18f&&yaw*error>0&&fabsf(yaw)>fabsf(error))yaw=error;
    float mid=car.angle+yaw*.5f;
    float nx=car.x+cosf(mid)*v*dt,ny=car.y+sinf(mid)*v*dt;
    if(solid(nx,ny)){
        car.speed=0;
        if(fabsf(v)>CRASH_SPEED&&car.invuln<=0)lose_life("CRASH!",85u,280u);
        else if(fabsf(v)>=DELIVERY_VIB_BUMP_SPEED){
            /* Ignore tiny repeated contacts when the accelerator is held
             * against a wall; only a moving impact gets a pulse. */
            uint8_t duty=(uint8_t)lroundf(25+35*clampf(fabsf(v)/CRASH_SPEED,0,1));
            delivery_vibrate(VIB_ASTEROID,duty,100u);
        }
    }else{car.x=nx;car.y=ny;car.speed=v;car.angle=wrap_angle(car.angle+yaw);}
    if(screen!=GAME)return;
    update_traffic(dt);
    if(car.invuln<=0)for(int i=0;i<MAX_TRUCKS;i++)if(trucks[i].active&&truck_hit(&trucks[i])){lose_life("TRUCK COLLISION!",100u,350u);break;}
    if(screen==GAME){
        if(lives<lives_before&&order!=WAITING&&remaining<=dt){new_wait();}
        else update_order(dt);
    }
}

/* Camera: map coordinates remain unchanged. Only world rendering is transformed.
 * The viewport is clipped before calling the HAL; HUD/menu coordinates stay fixed. */
static bool world_view;
static float camera_x,camera_y;
static int sx(float x){return (int)lroundf((x-camera_x)*DELIVERY_CAMERA_ZOOM+W/2.0f);}
static int sy(float y){return (int)lroundf((y-camera_y)*DELIVERY_CAMERA_ZOOM+(TOP+BOTTOM)/2.0f);}
static void camera_begin(void){camera_x=car.x;camera_y=car.y;world_view=true;}
static void screen_rect(int x,int y,int w,int h,uint16_t c){
    int x1=x+w,y1=y+h,top=world_view?TOP:0,bottom=world_view?BOTTOM:H;
    if(x<0)x=0;
    if(y<top)y=top;
    if(x1>W)x1=W;
    if(y1>bottom)y1=bottom;
    if(x1>x&&y1>y)lcd_fill_rect(x,y,x1-x,y1-y,c);
}
static void rect(int x,int y,int w,int h,uint16_t c){
    if(world_view){int x1=sx(x+w),y1=sy(y+h);x=sx(x);y=sy(y);w=x1-x;h=y1-y;}
    screen_rect(x,y,w,h,c);
}
/* Liang-Barsky clipping keeps diagonal GPS lines inside the playfield. */
static bool clip_bound(float p,float q,float *lo,float *hi){
    if(p==0)return q>=0;
    float t=q/p;
    if(p<0){if(t>*hi)return false;if(t>*lo)*lo=t;}
    else {if(t<*lo)return false;if(t<*hi)*hi=t;}
    return true;
}
static void line(int x0,int y0,int x1,int y1,uint16_t c){
    if(world_view){x0=sx(x0);x1=sx(x1);y0=sy(y0);y1=sy(y1);}
    float dx=x1-x0,dy=y1-y0,lo=0,hi=1;
    int top=world_view?TOP:0,bottom=(world_view?BOTTOM:H)-1;
    if(!clip_bound(-dx,x0,&lo,&hi)||!clip_bound(dx,W-1-x0,&lo,&hi)||
       !clip_bound(-dy,y0-top,&lo,&hi)||!clip_bound(dy,bottom-y0,&lo,&hi))return;
    lcd_line((int)lroundf(x0+lo*dx),(int)lroundf(y0+lo*dy),
             (int)lroundf(x0+hi*dx),(int)lroundf(y0+hi*dy),c);
}
static void text(int x,int y,const char *s,uint16_t c,int scale){
    if(!world_view){lcd_draw_text(x,y,s,c,scale);return;}
    x=sx(x);y=sy(y);scale*=DELIVERY_CAMERA_ZOOM;
    /* HAL has no glyph clipping: only render complete visible characters. */
    if(y<TOP||y+16*scale>BOTTOM)return;
    int cw=8*scale;
    while(*s&&x<0){x+=cw;s++;}
    if(!*s||x>=W)return;
    int n=(W-x)/cw;char buf[41];
    if(n>40)n=40;
    int i=0;while(i<n&&s[i]){buf[i]=s[i];i++;}buf[i]='\0';
    if(i)lcd_draw_text(x,y,buf,c,scale);
}
static void center(int y,const char *s,uint16_t c,int scale){text((W-(int)strlen(s)*8*scale)/2,y,s,c,scale);}
static void frame(int x,int y,int w,int h,uint16_t c){rect(x,y,w,2,c);rect(x,y+h-2,w,2,c);rect(x,y,2,h,c);rect(x+w-2,y,2,h,c);}
static void circle(int x,int y,int r,uint16_t c){for(int j=-r;j<=r;j++){int a=(int)sqrtf((float)(r*r-j*j));rect(x-a,y+j,2*a+1,1,c);}}
static void thick_line(Vec a,Vec b,uint16_t c){
    int x=(int)lroundf(a.x),y=(int)lroundf(a.y),xx=(int)lroundf(b.x),yy=(int)lroundf(b.y);
    if(x==xx)rect(x-1,y<yy?y:yy,3,abs(yy-y)+1,c);
    else if(y==yy)rect(x<xx?x:xx,y-1,abs(xx-x)+1,3,c);
    else{line(x,y,xx,yy,c);line(x+1,y,xx+1,yy,c);line(x,y+1,xx,yy+1,c);}
}
static Vec local(Vec pos,float a,float x,float y){float c=cosf(a),s=sinf(a);return (Vec){pos.x+c*x-s*y,pos.y+s*x+c*y};}
/* Fill a rotated rectangle using horizontal spans, not individual pixels. */
static void rotated_rect(Vec p,float a,float x,float y,float w,float h,uint16_t c){
    if(world_view){p=(Vec){sx(p.x),sy(p.y)};x*=DELIVERY_CAMERA_ZOOM;y*=DELIVERY_CAMERA_ZOOM;w*=DELIVERY_CAMERA_ZOOM;h*=DELIVERY_CAMERA_ZOOM;}
    Vec q[4]={local(p,a,x,y),local(p,a,x+w,y),local(p,a,x+w,y+h),local(p,a,x,y+h)};
    float lo=q[0].y,hi=q[0].y;for(int i=1;i<4;i++){lo=fminf(lo,q[i].y);hi=fmaxf(hi,q[i].y);}
    for(int j=(int)ceilf(lo);j<=(int)floorf(hi);j++){
        float l=INF,r=-INF;
        for(int i=0;i<4;i++){
            Vec u=q[i],v=q[(i+1)%4];
            if(fabsf(v.y-u.y)<.001f){if(fabsf(j-u.y)<.001f){l=fminf(l,fminf(u.x,v.x));r=fmaxf(r,fmaxf(u.x,v.x));}continue;}
            if(j>=fminf(u.y,v.y)&&j<=fmaxf(u.y,v.y)){float z=u.x+(j-u.y)*(v.x-u.x)/(v.y-u.y);l=fminf(l,z);r=fmaxf(r,z);}
        }
        if(l<=r){int x0=(int)ceilf(l),x1=(int)floorf(r);if(x1>=x0)screen_rect(x0,j,x1-x0+1,1,c);}
    }
}
static void draw_car(Vec p,float a,float scale,float steer){
    #define RR(x,y,w,h,c) rotated_rect(p,a,(x)*scale,(y)*scale,(w)*scale,(h)*scale,c)
    /* All four tires share the same dimensions and track width.
     * Only the front tires rotate with the steering angle. */
    for(int axle=-1;axle<=1;axle+=2){
        for(int side=-1;side<=1;side+=2){
            Vec wheel=local(p,a,axle*4.5f*scale,side*4.4f*scale);
            float wheel_angle=a+(axle>0?steer:0.0f);
            rotated_rect(wheel,wheel_angle,-2.2f*scale,-1.2f*scale,
                         4.4f*scale,2.4f*scale,BLACK);
        }
    }
    RR(-7,-4,14,8,BLACK);RR(-6,-3.5f,12,7,GOLD);
    RR(1,-3,3,6,RGB(174,224,235));RR(-4,-3,2,6,RGB(110,150,165));
    RR(5,-3,1.5f,2,WHITE);RR(5,1,1.5f,2,WHITE);
    RR(-6,-3,1,2,RED);RR(-6,1,1,2,RED);
    #undef RR
}
void delivery_draw_icon(int cx, int cy){
    bool previous_view = world_view;
    world_view = false;
    draw_car((Vec){cx,cy}, -PI/2, 3.2f,0);
    world_view = previous_view;
}
static void draw_truck(const Truck *t){
    TruckPose pose=truck_pose(t);Vec p=pose.p;float angle=pose.angle;
    rotated_rect(p,angle,-15,-6,30,12,BLACK);
    rotated_rect(p,angle,-14,-5,19,10,RGB(226,230,225));
    rotated_rect(p,angle,6,-5,8,10,RGB(83,150,190));
    rotated_rect(p,angle,10,-4,2,8,RGB(183,225,240));
    uint16_t tail=t->braking?RGB(255,55,38):RGB(153,43,36);
    float lamp=t->braking?3.0f:2.0f;
    rotated_rect(p,angle,-14,-4.5f,lamp,lamp,tail);
    rotated_rect(p,angle,-14,4.5f-lamp,lamp,lamp,tail);
    bool lit;int signal=truck_signal(t,&lit);
    if(signal&&lit){
        /* Amber lamps on the correct side at both ends, slightly outside
         * the body so they remain obvious on the 320x240 LCD. */
        float y=signal>0?4.5f:-7.5f;
        rotated_rect(p,angle,-15,y,3,3,AMBER);
        rotated_rect(p,angle,12,y,3,3,AMBER);
    }
}
static void draw_map(void){
    rect(0,WORLD_TOP,WORLD_W,WORLD_BOTTOM-WORLD_TOP,GRASS);
    for(int c=0;c<4;c++){int x=(int)nodes[c].x;rect(x-ROAD_HALF-2,WORLD_TOP,2*ROAD_HALF+4,WORLD_BOTTOM-WORLD_TOP,CURB);}
    for(int r=0;r<3;r++){int y=(int)nodes[4*r].y;rect(0,y-ROAD_HALF-2,WORLD_W,2*ROAD_HALF+4,CURB);}
    for(int c=0;c<4;c++){int x=(int)nodes[c].x;rect(x-ROAD_HALF,WORLD_TOP,2*ROAD_HALF,WORLD_BOTTOM-WORLD_TOP,ROAD);}
    for(int r=0;r<3;r++){int y=(int)nodes[4*r].y;rect(0,y-ROAD_HALF,WORLD_W,2*ROAD_HALF,ROAD);}
    /* Center markings stop before intersections. */
    for(int e=0;e<E;e++){
        Vec a=nodes[edges[e].a],b=nodes[edges[e].b];int len=(int)edge_len(e);
        for(int d=ROAD_HALF+4;d<len-ROAD_HALF-3;d+=13){int k=len-ROAD_HALF-3-d<6?len-ROAD_HALF-3-d:6;if(a.y==b.y)rect((int)a.x+d,(int)a.y,k,1,DASH);else rect((int)a.x,(int)a.y+d,1,k,DASH);}
    }
    /* Small parking approaches and contrasting rooftops. */
    for(int i=0;i<SITE_COUNT;i++){
        Rect b=sites[i].building;int x=(int)b.x,y=(int)b.y,w=(int)b.w,h=(int)b.h;
        Vec p=site_pos(i);int by=p.y<y?y:y+h,ry=(int)p.y+(p.y<y?ROAD_HALF:-ROAD_HALF);
        if(by!=ry)rect((int)p.x-5,by<ry?by:ry,10,abs(by-ry),CURB);
        rect(x+2,y+2,w,h,RGB(108,132,89));
        rect(x,y,w,h,sites[i].restaurant?RGB(241,195,100):RGB(234,215,184));
        rect(x,y,w,3,sites[i].restaurant?RGB(200,74,49):RGB(156,108,89));
        text(x+(w-(int)strlen(sites[i].label)*8)/2,y+1,sites[i].label,DARK,1);
    }
}

static void draw_goal(void){
    if(order==WAITING)return;
    for(int i=1;i<route.count;i++)thick_line(route.p[i-1],route.p[i],RED);
    int goal=order==PICKUP?pickup:customer;Vec p=site_pos(goal);int x=(int)p.x,y=(int)p.y;
    /* Touch the hollow target with any part of the car to complete the stop. */
    for(int a=0;a<360;a+=30){float rad=a*PI/180;int xx=x+(int)lroundf(GOAL_RADIUS*cosf(rad)),yy=y+(int)lroundf(GOAL_RADIUS*sinf(rad));rect(xx-1,yy-1,3,3,GOLD);}
    Rect b=sites[goal].building;frame((int)b.x-1,(int)b.y-1,(int)b.w+2,(int)b.h+2,GOLD);
}
static void heart(int x,int y){circle(x+4,y+4,4,RED);circle(x+11,y+4,4,RED);for(int i=0;i<8;i++)rect(x+i,y+5+i,16-2*i,1,RED);}
static void draw_game(void){
    char buf[48];
    world_view=false;
    /* Beyond the city boundary is dark grass, not a driveable extension. */
    rect(0,TOP,W,BOTTOM-TOP,RGB(76,105,66));
    camera_begin();draw_map();draw_goal();
    for(int i=0;i<MAX_TRUCKS;i++)if(trucks[i].active)draw_truck(&trucks[i]);
    if(car.invuln<=0||((int)(car.invuln*8)%2==0))draw_car(car_pos(),car.angle,1,steering_angle);
    world_view=false;
    /* Small screen-space warning labels, clipped to the gameplay viewport. */
    for(int i=0;i<MAX_TRUCKS;i++)if(trucks[i].active&&trucks[i].honk_display>0){
        Vec p=truck_pos(&trucks[i]);int x=sx(p.x),y=sy(p.y);
        if(x<0||x>=W||y<TOP||y>=BOTTOM)continue;
        x=(int)clampf(x-20,2,W-42);y=(int)clampf(y-36,TOP+1,BOTTOM-18);
        rect(x-1,y-1,42,18,DARK);text(x,y,"HONK!",GOLD,1);
    }
    if(honk_time>0){Vec p=local((Vec){W/2.0f,(TOP+BOTTOM)/2.0f},car.angle,34,0);text((int)p.x-16,(int)p.y-8,"BEEP",WHITE,1);}
    rect(0,0,W,TOP,DARK);rect(0,BOTTOM,W,H-BOTTOM,DARK);
    if(order==WAITING)snprintf(buf,sizeof buf,"Waiting for Order");else if(order==PICKUP)snprintf(buf,sizeof buf,"Pick up from %s",sites[pickup].name);else snprintf(buf,sizeof buf,"Deliver to %s",sites[customer].name);
    text(5,0,buf,GOLD,1);
    if(order!=WAITING){snprintf(buf,sizeof buf,"%2.0fs",ceilf(fmaxf(0,remaining)));text(280,0,buf,remaining<5?RED:WHITE,1);}
    if(notice_time>0)text(5,16,notice,WHITE,1);else {snprintf(buf,sizeof buf,"ORDERS %d",deliveries);text(5,16,buf,WHITE,1);}
    if(order!=WAITING){int bw=(int)(92*clampf(remaining/allowance,0,1));rect(223,21,92,5,RGB(83,101,99));if(bw)rect(223,21,bw,5,remaining<5?RED:GREEN);}
    for(int i=0;i<lives;i++)heart(4+i*17,221);
    snprintf(buf,sizeof buf,"PTS %d",score);text(94,220,buf,WHITE,1);
    /* Compact gear badge, brake indicator, and speed bar. */
    static const char *gear_names[]={"R","1","2","3"};
    rect(199,218,23,20,gear==GEAR_R?RED:RGB(70,100,100));
    text(206,220,gear_names[gear],WHITE,1);
    text(229,220,braking?"BRK":"SPD",braking?RED:WHITE,1);
    int bars=(int)ceilf(8*clampf(fabsf(car.speed)/DELIVERY_MAX_SPEED,0,1));for(int i=0;i<8;i++)rect(255+i*8,224,6,8,i<bars?(i>=6?RED:GOLD):RGB(75,92,91));
    if(paused){rect(36,65,248,112,DARK);frame(36,65,248,112,WHITE);center(77,"PAUSED",GOLD,2);center(119,"BT3: Resume",WHITE,1);center(142,"BT4: Quit to menu",WHITE,1);}
    lcd_update();
}
static void draw_menu(void){
    lcd_clear(GRASS);frame(8,8,304,224,WHITE);rect(16,16,288,60,DARK);
    /* Same baseline, different sizes/colors: 128 + 8 + 96 = 232 px. */
    text(35,40,"DELIVERY",BLUE,3);text(180,26,"DASH",GOLD,5);
    rect(24,100,165,26,DARK);text(33,105,"1  START GAME",WHITE,1);
    text(33,141,"2  CONTROLS",DARK,1);text(33,197,"3  QUIT",DARK,1);
    rect(203,93,91,119,ROAD);for(int y=100;y<210;y+=18)rect(247,y,3,9,DASH);
    draw_car((Vec){248,152},-PI/2,4.5f,0);frame(203,93,91,119,WHITE);
    lcd_update();
}
static void draw_controls(void){
    lcd_clear(DARK);frame(8,8,304,224,WHITE);center(15,"CONTROLS",GOLD,2);
    text(20,53,"POT 1 UP: Gas pedal",WHITE,1);
    text(20,73,"POT 2: R / 1 / 2 / 3 (low-high)",WHITE,1);
    text(20,93,"JOYSTICK: Aim travel direction",WHITE,1);
    text(20,113,"BT4: Brake   BT1: Honk",WHITE,1);
    text(20,133,"BT3: Pause   BT2: Brake",WHITE,1);
    rect(18,157,284,2,GRASS);
    center(164,"Follow the red route.",GOLD,1);
    center(181,"Touch the destination circle.",WHITE,1);
    center(207,"BT4 or BT3: Back",GOLD,1);lcd_update();
}
static void draw_gameover(void){
    char buf[40];lcd_clear(DARK);frame(8,8,304,224,WHITE);center(18,"SHIFT OVER!",RED,2);
    rect(42,58,236,78,RGB(48,74,73));frame(42,58,236,78,GOLD);center(65,"TOTAL EARNINGS",GOLD,1);
    snprintf(buf,sizeof buf,"$%d",score);center(91,buf,WHITE,2);
    snprintf(buf,sizeof buf,"Deliveries: %d",deliveries);center(143,buf,WHITE,1);
    snprintf(buf,sizeof buf,"Tips: $%d",tips);center(163,buf,WHITE,1);
    snprintf(buf,sizeof buf,"Best: $%d",high_score);center(183,buf,GOLD,1);
    center(207,"BT1: Retry   BT4: Menu",WHITE,1);lcd_update();
}
static unsigned buttons_now(void){unsigned b=0;for(int i=1;i<=4;i++)if(button_pressed(i))b|=1u<<(i-1);return b;}
static float analog(int p){return clampf(pot_read(p)/10000.0f,0,1);}
static void start_game(void){
    delivery_vibration_stop();
    memset(trucks,0,sizeof trucks);score=deliveries=tips=0;lives=3;next_life=1000;
    car=(Car){nodes[5].x,nodes[5].y,0,0,0};paused=false;notice_time=honk_time=0;
    float g=analog(DELIVERY_GEAR_POT);if(DELIVERY_GEAR_INVERT)g=1-g;
    gear=(Gear)(int)fminf(3,floorf(g*4));braking=false;steering_angle=0;
    spawn_time=1;traffic_honk_cooldown=0;accumulator=0;new_wait();screen=GAME;dirty=true;
}
void delivery_init(uint32_t now_ms){
    delivery_vibration_stop();
    rng^=now_ms+0x9e3779b9u;if(!rng)rng=1;
    last_ms=last_render=now_ms;accumulator=0;prev_buttons=buttons_now();screen=MENU;paused=false;dirty=true;drive_audio(false,0,false);
}
bool delivery_update(uint32_t now_ms){
    unsigned b=buttons_now(),pressed=b&~prev_buttons;prev_buttons=b;
    uint32_t elapsed=now_ms-last_ms;last_ms=now_ms;
    float throttle=0;
    #define BT(n) (1u<<((n)-1))
    if(screen==MENU){if(pressed&BT(1))start_game();else if(pressed&BT(2)){screen=CONTROLS;dirty=true;}else if(pressed&(BT(3)|BT(4))){drive_audio(false,0,false);delivery_vibration_stop();return true;}}
    else if(screen==CONTROLS){if(pressed&(BT(3)|BT(4))){screen=MENU;dirty=true;}}
    else if(screen==GAMEOVER){if(pressed&BT(1))start_game();else if(pressed&(BT(3)|BT(4))){delivery_vibration_stop();screen=MENU;dirty=true;}}
    else if(screen==GAME){
        bool was_paused=paused;
        if(pressed&BT(3)){paused=!paused;accumulator=0;elapsed=0;dirty=true;if(paused)delivery_vibration_stop();}
        if(was_paused&&paused&&(pressed&BT(4))){delivery_vibration_stop();screen=MENU;paused=false;dirty=true;}
        else if(!paused){
            if(pressed&BT(1))honk_time=.5f;
            throttle=analog(DELIVERY_THROTTLE_POT);if(DELIVERY_THROTTLE_INVERT)throttle=1-throttle;
            throttle=clampf((throttle-.06f)/.94f,0,1);
            float g=analog(DELIVERY_GEAR_POT);if(DELIVERY_GEAR_INVERT)g=1-g;
            Gear old_gear=gear;
            gear=gear_from_pot(g,gear);
            if(gear!=old_gear)delivery_vibrate(VIB_LAUNCH,45u,90u);
            float jx=2*analog(DELIVERY_JOY_X)-1,jy=2*analog(DELIVERY_JOY_Y)-1;
            if(DELIVERY_JOY_X_INVERT)jx=-jx;
            if(DELIVERY_JOY_Y_INVERT)jy=-jy;
            bool was_braking=braking;
            braking=(b&(BT(4)|BT(2)))!=0;
            if(braking&&!was_braking&&fabsf(car.speed)>8.0f){
                float speed=clampf(fabsf(car.speed)/DELIVERY_MAX_SPEED,0,1);
                delivery_vibrate(VIB_ASTEROID,(uint8_t)lroundf(35+25*speed),
                                 (uint32_t)lroundf(100+80*speed));
            }
            accumulator+=fminf(elapsed*.001f,.25f);
            while(accumulator>=STEP&&screen==GAME){physics(STEP,throttle,braking,jx,jy);accumulator-=STEP;}
        }
    }
    #undef BT
    drive_audio(screen==GAME&&!paused,throttle,braking);
    drive_vibration(screen==GAME&&!paused,throttle);
    if(dirty||(screen==GAME&&!paused&&(uint32_t)(now_ms-last_render)>=DELIVERY_RENDER_MS)){
        dirty=false;last_render=now_ms;
        switch(screen){case MENU:draw_menu();break;case CONTROLS:draw_controls();break;case GAME:draw_game();break;case GAMEOVER:draw_gameover();break;}
    }
    return false;
}
