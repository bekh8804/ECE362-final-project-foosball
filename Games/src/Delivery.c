#include "Delivery.h"
#include "console.h"
#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdlib.h>

/* HAL inputs: override at compile time if wiring differs. */
#ifndef DELIVERY_BRAKE_POT
#define DELIVERY_BRAKE_POT 1
#endif
#ifndef DELIVERY_THROTTLE_POT
#define DELIVERY_THROTTLE_POT 2
#endif
#ifndef DELIVERY_STEER_POT
#define DELIVERY_STEER_POT 3
#endif
#ifndef DELIVERY_STEER_INVERT
#define DELIVERY_STEER_INVERT 1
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
#define DELIVERY_MAX_SPEED 144.0f
#endif
#ifndef DELIVERY_ORDER_SECONDS
#define DELIVERY_ORDER_SECONDS 60.0f
#endif
#ifndef DELIVERY_CAMERA_ZOOM
#define DELIVERY_CAMERA_ZOOM 2
#endif
#define ROAD_HALF 15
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

typedef struct { float x,y; } Vec;
typedef struct { int a,b; } Edge;
typedef struct { float x,y,w,h; } Rect;
typedef struct { const char *name,*label; bool restaurant; int edge; float t; Rect building; } Site;
typedef struct { float x,y,angle,speed,invuln; } Car;
typedef struct { bool active; int from,to; float t,speed; } Truck;
typedef enum { MENU, CONTROLS, GAME, GAMEOVER } Screen;
typedef enum { WAITING, PICKUP, DELIVER } Order;
typedef struct { int edge; float t; Vec p; } Projection;
typedef struct { Vec p[N+4]; int count; float distance; } Route;

static const Vec nodes[N] = {
    {24,52},{114,52},{206,52},{296,52},
    {24,124},{114,124},{206,124},{296,124},
    {24,196},{114,196},{206,196},{296,196}
};
static const Edge edges[E] = {
    {0,1},{1,2},{2,3},{4,5},{5,6},{6,7},{8,9},{9,10},{10,11},
    {0,4},{1,5},{2,6},{3,7},{4,8},{5,9},{6,10},{7,11}
};
/* Every destination is an actual point on the road, beside its building. */
static const Site sites[SITE_COUNT] = {
    {"McDorito","MCD",true,0,.36f,{42,69,54,17}},
    {"120W","120W",false,3,.65f,{42,90,54,17}},
    {"Pizza Byte","PZZA",true,1,.36f,{132,69,56,17}},
    {"122W","122W",false,4,.65f,{132,90,56,17}},
    {"124W","124W",false,2,.36f,{224,69,54,17}},
    {"126W","126W",false,5,.65f,{224,90,54,17}},
    {"128W","128W",false,3,.36f,{42,141,54,17}},
    {"130W","130W",false,6,.65f,{42,162,54,17}},
    {"Taco Port","TACO",true,4,.36f,{132,141,56,17}},
    {"132W","132W",false,7,.65f,{132,162,56,17}},
    {"134W","134W",false,5,.36f,{224,141,54,17}},
    {"136W","136W",false,8,.65f,{224,162,54,17}}
};
static Screen screen;
static Order order;
static Car car;
static Truck trucks[MAX_TRUCKS];
static Route route;
static int pickup,customer,lives,score,deliveries,tips,high_score,next_life;
static float remaining,allowance,wait_time,spawn_time,route_time,stop_time,notice_time,honk_time,reverse_hold;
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
static Vec truck_pos(const Truck *t){return lerp(nodes[t->from],nodes[t->to],t->t);}
static bool solid(float x,float y){
    if(x<CAR_R||x>W-1-CAR_R||y<TOP+CAR_R||y>BOTTOM-1-CAR_R)return true;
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
    route_time=0;stop_time=0;reverse_hold=0;
}
static void message(const char *s){notice=s;notice_time=1.8f;}
static void lose_life(const char *why){
    if(lives<=0)return;
    --lives;message(why);if(lives==0){if(score>high_score)high_score=score;screen=GAMEOVER;dirty=true;return;}respawn();
}
static void new_wait(void){order=WAITING;wait_time=2+2*rand01();remaining=0;route.count=0;stop_time=0;}
static void give_order(void){
    static const int restaurants[]={0,2,8};
    pickup=restaurants[random_n(3)];do{customer=random_n(SITE_COUNT);}while(sites[customer].restaurant);
    Route a=find_route(car_pos(),pickup);
    allowance=DELIVERY_ORDER_SECONDS;
    remaining=allowance;order=PICKUP;route=a;route_time=0;stop_time=0;message("NEW ORDER!");
}
static void finish_order(void){
    int tip=(int)(100.0f*clampf((remaining/allowance-.15f)/.55f,0,1)+.5f);
    score+=100+tip;tips+=tip;deliveries++;
    bool extra=false;while(score>=next_life){if(lives<5){lives++;extra=true;}next_life+=1000;}
    if(score>high_score)high_score=score;
    message(extra?"EXTRA LIFE!":tip>0?"DELIVERED + TIP!":"DELIVERED!");new_wait();
}
static void update_order(float dt){
    if(order==WAITING){wait_time-=dt;if(wait_time<=0)give_order();return;}
    remaining-=dt;
    if(remaining<=0){lose_life("ORDER EXPIRED!");new_wait();return;}
    int goal=order==PICKUP?pickup:customer;
    if(dist(car_pos(),site_pos(goal))<=14&&fabsf(car.speed)<=12){
        stop_time+=dt;
        if(stop_time>=.35f){stop_time=0;if(order==PICKUP){order=DELIVER;route_time=0;message("ORDER PICKED UP!");}else{finish_order();return;}}
    }else stop_time=0;
    route_time-=dt;
    if(route_time<=0){route=find_route(car_pos(),order==PICKUP?pickup:customer);route_time=.18f;}
}
static void spawn_truck(void){
    int slot=-1;for(int i=0;i<MAX_TRUCKS;i++)if(!trucks[i].active){slot=i;break;}if(slot<0)return;
    static const int gates[]={0,1,2,3,4,7,8,9,10,11};
    for(int tries=0;tries<24;tries++){
        int u=gates[random_n(10)];if(dist(nodes[u],car_pos())<65||near_truck(nodes[u],42))continue;
        int opts[4],n=0;for(int e=0;e<E;e++){if(edges[e].a==u)opts[n++]=edges[e].b;else if(edges[e].b==u)opts[n++]=edges[e].a;}
        trucks[slot]=(Truck){true,u,opts[random_n(n)],0,25+rand01()*13+fminf(deliveries*.4f,12)};return;
    }
}
static void update_traffic(float dt){
    int active=0;for(int i=0;i<MAX_TRUCKS;i++)if(trucks[i].active)active++;
    int wanted=deliveries<5?1:deliveries<10?2:deliveries<20?3:deliveries<30?4:5;
    spawn_time-=dt;if(active<wanted&&spawn_time<=0){spawn_truck();spawn_time=1.5f+rand01()*2;}
    for(int i=0;i<MAX_TRUCKS;i++){
        Truck *t=&trucks[i];if(!t->active)continue;
        t->t+=t->speed*dt/dist(nodes[t->from],nodes[t->to]);
        if(t->t>=1){
            int u=t->to,opts[4],n=0;
            bool boundary=(u<4||u>=8||u%4==0||u%4==3);
            if(boundary&&random_n(5)==0){t->active=false;continue;}
            for(int e=0;e<E;e++){int v=edges[e].a==u?edges[e].b:edges[e].b==u?edges[e].a:-1;if(v>=0&&v!=t->from)opts[n++]=v;}
            int v=n?opts[random_n(n)]:t->from;t->from=u;t->to=v;t->t=0;
        }
    }
}
static bool truck_hit(const Truck *t){
    Vec p=truck_pos(t),a=nodes[t->from],b=nodes[t->to];float dx=car.x-p.x,dy=car.y-p.y;
    float hx=a.y==b.y?15:6,hy=a.y==b.y?6:15;
    dx-=clampf(dx,-hx,hx);dy-=clampf(dy,-hy,hy);return dx*dx+dy*dy<CAR_R*CAR_R;
}
static void physics(float dt,float throttle,float brake,float steer,bool handbrake){
    if(car.invuln>0)car.invuln=fmaxf(0,car.invuln-dt);
    if(honk_time>0)honk_time-=dt;
    if(notice_time>0)notice_time-=dt;
    int lives_before=lives;
    float v=car.speed;
    if(brake<.06f||v>0||handbrake||throttle>.08f)reverse_hold=0;
    if(handbrake){float f=250*dt;v=v>0?fmaxf(0,v-f):fminf(0,v+f);}
    else if(brake>.06f){
        if(v>0)v=fmaxf(0,v-260*brake*dt);
        else if(throttle<.08f){reverse_hold+=dt;if(reverse_hold>.65f)v=fmaxf(-32,v-48*brake*dt);}
    }else if(throttle>.06f){v=fminf(DELIVERY_MAX_SPEED,v+120*throttle*dt);}
    else {float f=(10+fabsf(v)*.22f)*dt;v=v>0?fmaxf(0,v-f):fminf(0,v+f);}
    float turning=clampf(fabsf(v)/20,0,1)*clampf(1.2f-fabsf(v)/215,.55f,1.0f);
    car.angle+=steer*3.8f*turning*dt*(v<0?-1:1);
    if(car.angle>PI)car.angle-=2*PI;
    if(car.angle<-PI)car.angle+=2*PI;
    float nx=car.x+cosf(car.angle)*v*dt,ny=car.y+sinf(car.angle)*v*dt;
    if(solid(nx,ny)){
        car.speed=0;if(fabsf(v)>48&&car.invuln<=0)lose_life("CRASH!");
    }else{car.x=nx;car.y=ny;car.speed=v;}
    if(screen!=GAME)return;
    update_traffic(dt);
    if(car.invuln<=0)for(int i=0;i<MAX_TRUCKS;i++)if(trucks[i].active&&truck_hit(&trucks[i])){lose_life("TRUCK COLLISION!");break;}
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
static void draw_car(Vec p,float a,float scale){
    #define RR(x,y,w,h,c) rotated_rect(p,a,(x)*scale,(y)*scale,(w)*scale,(h)*scale,c)
    RR(-6,-5,4,2,BLACK);RR(3,-5,4,2,BLACK);RR(-6,3,4,2,BLACK);RR(3,3,4,2,BLACK);
    RR(-7,-4,14,8,BLACK);RR(-6,-3.5f,12,7,GOLD);
    RR(1,-3,3,6,RGB(174,224,235));RR(-4,-3,2,6,RGB(110,150,165));
    RR(5,-3,1.5f,2,WHITE);RR(5,1,1.5f,2,WHITE);
    RR(-6,-3,1,2,RED);RR(-6,1,1,2,RED);
    #undef RR
}
void delivery_draw_icon(int cx, int cy){
    bool previous_view = world_view;
    world_view = false;
    draw_car((Vec){cx,cy}, -PI/2, 3.2f);
    world_view = previous_view;
}
static void draw_truck(const Truck *t){
    Vec p=truck_pos(t),a=nodes[t->from],b=nodes[t->to];float angle=atan2f(b.y-a.y,b.x-a.x);
    rotated_rect(p,angle,-15,-6,30,12,BLACK);
    rotated_rect(p,angle,-14,-5,19,10,RGB(226,230,225));
    rotated_rect(p,angle,6,-5,8,10,RGB(83,150,190));
    rotated_rect(p,angle,10,-4,2,8,RGB(183,225,240));
    rotated_rect(p,angle,-13,-4,2,2,RED);rotated_rect(p,angle,-13,2,2,2,RED);
}
static void draw_map(void){
    rect(0,TOP,W,BOTTOM-TOP,GRASS);
    for(int c=0;c<4;c++){int x=(int)nodes[c].x;rect(x-ROAD_HALF-2,TOP,2*ROAD_HALF+4,BOTTOM-TOP,CURB);}
    for(int r=0;r<3;r++){int y=(int)nodes[4*r].y;rect(0,y-ROAD_HALF-2,W,2*ROAD_HALF+4,CURB);}
    for(int c=0;c<4;c++){int x=(int)nodes[c].x;rect(x-ROAD_HALF,TOP,2*ROAD_HALF,BOTTOM-TOP,ROAD);}
    for(int r=0;r<3;r++){int y=(int)nodes[4*r].y;rect(0,y-ROAD_HALF,W,2*ROAD_HALF,ROAD);}
    /* Center markings stop before intersections. */
    for(int e=0;e<E;e++){
        Vec a=nodes[edges[e].a],b=nodes[edges[e].b];int len=(int)edge_len(e);
        for(int d=19;d<len-18;d+=13){int k=len-18-d<6?len-18-d:6;if(a.y==b.y)rect((int)a.x+d,(int)a.y,k,1,DASH);else rect((int)a.x,(int)a.y+d,1,k,DASH);}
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
    /* Hollow target: center remains unobscured for precise stopping. */
    for(int a=0;a<360;a+=30){float rad=a*PI/180;int xx=x+(int)lroundf(13*cosf(rad)),yy=y+(int)lroundf(13*sinf(rad));rect(xx-1,yy-1,3,3,GOLD);}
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
    if(car.invuln<=0||((int)(car.invuln*8)%2==0))draw_car(car_pos(),car.angle,1);
    world_view=false;
    if(honk_time>0){Vec p=local((Vec){W/2.0f,(TOP+BOTTOM)/2.0f},car.angle,34,0);text((int)p.x-16,(int)p.y-8,"BEEP",WHITE,1);}
    rect(0,0,W,TOP,DARK);rect(0,BOTTOM,W,H-BOTTOM,DARK);
    if(order==WAITING)snprintf(buf,sizeof buf,"Waiting for Order");else if(order==PICKUP)snprintf(buf,sizeof buf,"Pick up from %s",sites[pickup].name);else snprintf(buf,sizeof buf,"Deliver to %s",sites[customer].name);
    text(5,0,buf,GOLD,1);
    if(order!=WAITING){snprintf(buf,sizeof buf,"%2.0fs",ceilf(fmaxf(0,remaining)));text(280,0,buf,remaining<5?RED:WHITE,1);}
    if(notice_time>0)text(5,16,notice,WHITE,1);else {snprintf(buf,sizeof buf,"ORDERS %d",deliveries);text(5,16,buf,WHITE,1);}
    if(order!=WAITING){int bw=(int)(92*clampf(remaining/allowance,0,1));rect(223,21,92,5,RGB(83,101,99));if(bw)rect(223,21,bw,5,remaining<5?RED:GREEN);}
    for(int i=0;i<lives;i++)heart(4+i*17,221);
    snprintf(buf,sizeof buf,"PTS %d",score);text(94,220,buf,WHITE,1);
    text(220,220,car.speed<-.5f?"REV":"SPD",WHITE,1);
    int bars=(int)ceilf(8*clampf(fabsf(car.speed)/DELIVERY_MAX_SPEED,0,1));for(int i=0;i<8;i++)rect(250+i*8,224,6,8,i<bars?(i>=6?RED:GOLD):RGB(75,92,91));
    if(paused){rect(36,65,248,112,DARK);frame(36,65,248,112,WHITE);center(77,"PAUSED",GOLD,2);center(119,"BT3: Resume",WHITE,1);center(142,"BT4: Quit to menu",WHITE,1);}
    lcd_update();
}
static void draw_menu(void){
    lcd_clear(GRASS);frame(8,8,304,224,WHITE);rect(16,16,288,70,DARK);
    center(20,"DELIVERY",WHITE,2);center(52,"DASH",GOLD,2);
    rect(24,100,165,26,DARK);text(33,105,"1  START GAME",WHITE,1);
    text(33,141,"2  CONTROLS",DARK,1);text(33,197,"3  QUIT",DARK,1);
    rect(203,93,91,119,ROAD);for(int y=100;y<210;y+=18)rect(247,y,3,9,DASH);
    draw_car((Vec){248,152},-PI/2,4.5f);frame(203,93,91,119,WHITE);
    lcd_update();
}
static void draw_controls(void){
    lcd_clear(DARK);frame(8,8,304,224,WHITE);center(15,"CONTROLS",GOLD,2);
    text(20,53,"POT 1 DOWN: Brake / Reverse",WHITE,1);
    text(20,73,"POT 2 UP:   Accelerator",WHITE,1);
    text(20,93,"JOYSTICK X: Steering",WHITE,1);
    text(20,113,"BT1: Honk  BT2: Handbrake",WHITE,1);
    text(20,133,"BT3: Pause",WHITE,1);
    rect(18,157,284,2,GRASS);
    center(164,"Follow the red route.",GOLD,1);
    center(181,"Stop at the marked destination.",WHITE,1);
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
    memset(trucks,0,sizeof trucks);score=deliveries=tips=0;lives=3;next_life=1000;
    car=(Car){114,124,0,0,0};paused=false;notice_time=honk_time=reverse_hold=0;spawn_time=1;accumulator=0;new_wait();screen=GAME;dirty=true;
}
void delivery_init(uint32_t now_ms){
    rng^=now_ms+0x9e3779b9u;if(!rng)rng=1;
    last_ms=last_render=now_ms;accumulator=0;prev_buttons=buttons_now();screen=MENU;paused=false;dirty=true;
}
bool delivery_update(uint32_t now_ms){
    unsigned b=buttons_now(),pressed=b&~prev_buttons;prev_buttons=b;
    uint32_t elapsed=now_ms-last_ms;last_ms=now_ms;
    #define BT(n) (1u<<((n)-1))
    if(screen==MENU){if(pressed&BT(1))start_game();else if(pressed&BT(2)){screen=CONTROLS;dirty=true;}else if(pressed&(BT(3)|BT(4)))return true;}
    else if(screen==CONTROLS){if(pressed&(BT(3)|BT(4))){screen=MENU;dirty=true;}}
    else if(screen==GAMEOVER){if(pressed&BT(1))start_game();else if(pressed&(BT(3)|BT(4))){screen=MENU;dirty=true;}}
    else if(screen==GAME){
        if(pressed&BT(3)){paused=!paused;accumulator=0;elapsed=0;dirty=true;}
        if(paused&&(pressed&BT(4))){screen=MENU;paused=false;dirty=true;}
        else if(!paused){
            if(pressed&BT(1))honk_time=.5f;
            float throttle=analog(DELIVERY_THROTTLE_POT),brake=1-analog(DELIVERY_BRAKE_POT),steer=2*analog(DELIVERY_STEER_POT)-1;
            if(DELIVERY_STEER_INVERT)steer=-steer;
            if(fabsf(steer)<.09f)steer=0;else steer=copysignf((fabsf(steer)-.09f)/.91f,steer);
            accumulator+=fminf(elapsed*.001f,.25f);
            while(accumulator>=STEP&&screen==GAME){physics(STEP,throttle,brake,steer,(b&BT(2))!=0);accumulator-=STEP;}
        }
    }
    #undef BT
    if(dirty||(screen==GAME&&!paused&&(uint32_t)(now_ms-last_render)>=DELIVERY_RENDER_MS)){
        dirty=false;last_render=now_ms;
        switch(screen){case MENU:draw_menu();break;case CONTROLS:draw_controls();break;case GAME:draw_game();break;case GAMEOVER:draw_gameover();break;}
    }
    return false;
}
