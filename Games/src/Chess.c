/* Chess.c - two Proton consoles, UART, host-authoritative chess.
 * Uses the same console.h/pwm.h interface as Foosball.c. No direct GPIO access.
 * White = host, Black = join; both boards show their own color at the bottom.
 * Separate protocol version/length prevents Foosball packets being accepted.
 */
#include "Chess.h"
#include "console.h"
#include "pwm.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdatomic.h>
#ifndef PWM_AUDIO_DISABLED
#include "pico/time.h"
#endif
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize ("O2")
#endif

#define W 320
#define H 240
#define POT_JOY_VERTICAL 4
#define POT_JOY_HORIZONTAL 3
#ifndef CHESS_JOY_INVERT_VERTICAL
#define CHESS_JOY_INVERT_VERTICAL 0
#endif
#ifndef CHESS_JOY_INVERT_HORIZONTAL
#define CHESS_JOY_INVERT_HORIZONTAL 0
#endif
#ifndef CHESS_TEXT_ADVANCE
#define CHESS_TEXT_ADVANCE 6
#endif
#define HELLO_MS 150u
#define NET_MS 100u
#define TIMEOUT_MS 1800u
#define BT1 1u
#define BT2 2u
#define BT3 4u
#define BT4 8u
#define BT5 16u
#define CHESS_BOT_MIN_MS 1000u
#define CHESS_JOY_REPEAT_DELAY_MS 500u
#define CHESS_JOY_REPEAT_MS 105u
#define CHESS_VIB_LIGHT_MS 75u
#define CHESS_VIB_MEDIUM_MS 160u
#define CHESS_VIB_HARD_MS 270u
#define CHESS_VIB_END_MS 700u
/* Continuous pre-spin only while a chess match is active. */
#define CHESS_VIB_IDLE_DUTY 30u
#define NO_SQ 255u
#define WHITE 0
#define BLACK 1
#define FLAG 0x7e
#define ESC 0x7d
#define VERSION 0x47 /* includes accepted/requested slam strength */
#define CHESS_SLAM_POT 1
#define CHESS_ANIM_FRAME_MS 25u
/* Slide1 gesture uses normalized 0..255 pull (10000 at rest).
 * A rapid return to rest commits; a controlled return cancels. */
#define CHESS_SLAM_ARM 32u
#define CHESS_SLAM_REST 6u
#define CHESS_SLAM_RELEASE_MS 180u
static bool chess_3d_enabled=true;
bool chess_get_3d_enabled(void) {return chess_3d_enabled;}
void chess_set_3d_enabled(bool enabled) {chess_3d_enabled=enabled;}
#define CHESS_COUNTDOWN_MS 3000u
#define CHESS_COUNTDOWN_VIB_MS 75u
#define CHESS_START_VIB_MS 500u
#define GIFT_MS 15000u
#define CLOCK_MAX_MS 5999000u
static const uint8_t time_choices[]={0,1,3,5,10,15};
static const uint8_t increment_choices[]={0,1,2,3,5,10,15,30};

enum { ROLE_NONE, ROLE_HOST, ROLE_JOIN };
enum { F_READY=1, F_RETRY=2, F_BYE=4, F_REQUEST=8 };
enum { EMPTY, PAWN, KNIGHT, BISHOP, ROOK, QUEEN, KING };
enum { LIVE, WHITE_WIN, BLACK_WIN, STALEMATE, MATERIAL, FIVEFOLD, SEVENTYFIVE,
       THREEFOLD, FIFTY, AGREED, FLAG_DRAW };
enum { END_NORMAL, END_RESIGN, END_FLAG };
enum { E_MOVE=1, E_CAPTURE=2, E_CHECK=4, E_PAWN=8 };
enum { REQ_MOVE=1, REQ_DRAW=2, REQ_OFFER, REQ_ACCEPT, REQ_DECLINE, REQ_RESIGN, REQ_GIFT };
/* Board index = row*8+file, a8=0, h1=63. Piece bit 3 means black. */
typedef struct {
    uint8_t b[64], turn, rights, ep, half, result, last_from, last_to, event, claim;
    uint16_t ply;
} Position;
typedef struct { uint8_t from, to, promo; } Move;
/* 32-byte board + metadata. No C struct is transmitted. */
enum { P_VER=0,P_ROLE=1,P_STATE=2,P_FLAGS=3,P_ID=4,P_PEER=8,P_ROUND=12,
       P_PLY=14,P_REQ=16,P_KIND=18,P_FROM=19,P_TO=20,P_PROMO=21,P_ACK=22,
       P_TURN=24,P_RIGHTS=25,P_EP=26,P_HALF=27,P_RESULT=28,P_LAST_FROM=29,
       P_LAST_TO=30,P_EVENT=31,P_CLAIM=32,P_BOARD=33,P_CLOCK_W=65,P_CLOCK_B=69,P_TIME_CONTROL=73,
       P_OFFER=74,P_END_REASON=75,P_ACK_OK=76,P_INCREMENT=77,P_COUNTDOWN=78,P_SLAM=80,P_CRC=81,PACKET_LEN=82 };
static struct {
    ChessScreen screen;
    uint8_t role, bot;
    bool bot_job;
    uint32_t bot_started;
    uint8_t time_index, increment_index, setup_level, offer, end_reason, options;
    bool ack_ok;
    uint32_t clocks[2], clock_at;
    uint16_t countdown_ms;
    int8_t countdown_cue;
    bool result_overlay, peer_gone;
    uint32_t id,peer,last_rx,last_tx,last_frame,closing_id,closing_peer,closing_until;
    uint8_t closing_role;
    uint16_t round, request_id, ack, pending_ply;
    uint8_t request_kind;
    Move request;
    uint8_t request_slam, last_slam, meter;
    bool slam_active, slam_landed;
    bool gesture_armed, gesture_blocked, gesture_falling;
    uint8_t gesture_peak;
    uint32_t gesture_peak_at;
    Move gesture_move;
    uint32_t now, slam_at;
    int tilt;
    bool ready,other_ready,retry,other_retry,dirty,pending,exit_after_close;
    unsigned buttons;
    uint8_t rx[PACKET_LEN],tx[PACKET_LEN*2+2];
    unsigned rx_n,tx_n,tx_pos;
    bool rx_escape,rx_bad,rx_started;
    Position p;
    int cursor, selected, promotion_to, promotion_index, joy_x, joy_y;
    uint32_t joy_next;
    uint64_t targets;
    const char *notice, *game_notice;
} g;
static uint32_t serial_nonce;
/* Exact repetition keys, at most 151 positions in a reversible sequence. */
typedef struct { uint8_t packed[32], turn, rights, ep; } RepeatKey;
static RepeatKey history[151];
static unsigned history_n;

/* ==================== Chess rules ==================== */
static int color(int p) { return (p & 8) ? BLACK : WHITE; }
static int type(int p) { return p & 7; }
static int piece(int side,int t) { return t | (side ? 8 : 0); }
static int sign(int n) { return (n>0)-(n<0); }
static bool inside(int x,int y) { return x>=0 && x<8 && y>=0 && y<8; }
static bool own(int p,int side) { return p && color(p)==side; }
static bool clear_path(const Position *p,int f,int t) {
    int x=f%8,y=f/8,dx=sign(t%8-x),dy=sign(t/8-y);
    x+=dx; y+=dy;
    while (x!=t%8 || y!=t/8) {
        if (!inside(x,y)||p->b[y*8+x]) return false;
        x+=dx; y+=dy;
    }
    return true;
}
static bool attacked(const Position *p,int t,int by) {
    if(t<0 || t>=64) return false;
    for(int f=0;f<64;f++) {
        int a=p->b[f]; if(!own(a,by)||f==t) continue;
        int dx=t%8-f%8,dy=t/8-f/8,ax=abs(dx),ay=abs(dy);
        switch(type(a)) {
        case PAWN: if(ax==1 && dy==(by==WHITE?-1:1)) return true; break;
        case KNIGHT: if(ax*ay==2) return true; break;
        case KING: if(ax<=1 && ay<=1) return true; break;
        case BISHOP: if(ax==ay && clear_path(p,f,t)) return true; break;
        case ROOK: if((!dx||!dy) && clear_path(p,f,t)) return true; break;
        case QUEEN: if((!dx||!dy||ax==ay) && clear_path(p,f,t)) return true; break;
        }
    }
    return false;
}
static int king_square(const Position *p,int side) {
    for(int i=0;i<64;i++) if(p->b[i]==piece(side,KING)) return i;
    return -1;
}
static bool in_check(const Position *p,int side) {
    int k=king_square(p,side); return k<0 || attacked(p,k,1-side);
}
static uint8_t rook_right(int sq) {
    switch(sq) { case 63:return 1; case 56:return 2; case 7:return 4; case 0:return 8; default:return 0; }
}
static bool pseudo(const Position *p,Move m) {
    int f=m.from,t=m.to; if(f>=64||t>=64||f==t) return false;
    int a=p->b[f],b=p->b[t],side=p->turn;
    if(!own(a,side)||own(b,side)||type(b)==KING) return false;
    int dx=t%8-f%8,dy=t/8-f/8,ax=abs(dx),ay=abs(dy),d=side==WHITE?-1:1;
    bool promotion=type(a)==PAWN && t/8==(side==WHITE?0:7);
    if(promotion ? !(m.promo==QUEEN||m.promo==ROOK||m.promo==BISHOP||m.promo==KNIGHT) : m.promo!=0) return false;
    switch(type(a)) {
    case PAWN:
        if(dx==0 && !b) {
            if(dy==d) return true;
            return dy==2*d && f/8==(side==WHITE?6:1) && !p->b[f+8*d];
        }
        if(ax==1 && dy==d) return b || (t==p->ep && p->b[t-8*d]==piece(1-side,PAWN));
        return false;
    case KNIGHT:return ax*ay==2;
    case BISHOP:return ax==ay && clear_path(p,f,t);
    case ROOK:return (!dx||!dy) && clear_path(p,f,t);
    case QUEEN:return (!dx||!dy||ax==ay) && clear_path(p,f,t);
    case KING:
        if(ax<=1 && ay<=1) return true;
        if(dy||ax!=2||f!=(side==WHITE?60:4)||in_check(p,side)) return false;
        {
            int step=sign(dx),r=f+(step>0?3:-4);
            int bit=(step>0?1:2)<<(side*2);
            if(!(p->rights&bit)||p->b[r]!=piece(side,ROOK)||!clear_path(p,f,r)) return false;
            Position mid=*p; mid.b[f]=0; mid.b[f+step]=a;
            return !attacked(&mid,f+step,1-side);
        }
    default:return false;
    }
}
static void apply(Position *p,Move m) {
    int f=m.from,t=m.to,a=p->b[f],b=p->b[t],side=p->turn;
    bool capture=b!=0;
    if(type(a)==PAWN && t==p->ep && !b && f%8!=t%8) {
        p->b[t+(side==WHITE?8:-8)]=0; capture=true;
    }
    p->b[f]=0; p->b[t]=(uint8_t)(m.promo?piece(side,m.promo):a);
    if(type(a)==KING) {
        p->rights &= (uint8_t)~(3u<<(side*2));
        if(abs(t-f)==2) { int r=f+(t>f?3:-4),rt=f+(t>f?1:-1); p->b[rt]=p->b[r];p->b[r]=0; }
    }
    if(type(a)==ROOK) p->rights &= (uint8_t)~rook_right(f);
    if(type(b)==ROOK) p->rights &= (uint8_t)~rook_right(t);
    p->ep=type(a)==PAWN&&abs(t-f)==16?(uint8_t)((t+f)/2):NO_SQ;
    p->half=type(a)==PAWN||capture?0:(uint8_t)(p->half+1);
    p->turn=(uint8_t)(1-side);p->ply++;p->last_from=(uint8_t)f;p->last_to=(uint8_t)t;
    p->event=(uint8_t)(E_MOVE|(capture?E_CAPTURE:0)|(type(a)==PAWN?E_PAWN:0));
}
static bool legal(const Position *p,Move m) {
    if(!pseudo(p,m)) return false;
    Position q=*p;apply(&q,m);return !in_check(&q,p->turn);
}
static Move move_for(const Position *p,int f,int t) {
    return (Move){(uint8_t)f,(uint8_t)t,(uint8_t)(type(p->b[f])==PAWN && (t/8==0||t/8==7)?QUEEN:0)};
}
static bool has_move(const Position *p) {
    for(int f=0;f<64;f++) if(own(p->b[f],p->turn))
        for(int t=0;t<64;t++) if(legal(p,move_for(p,f,t))) return true;
    return false;
}
static bool insufficient(const Position *p) {
    int minor=0, knights=0, square_color=-1; bool same=true;
    for(int i=0;i<64;i++) {
        int a=type(p->b[i]);if(!a||a==KING) continue;
        if(a!=BISHOP&&a!=KNIGHT) return false;
        minor++; if(a==KNIGHT) knights++;
        else { int c=(i/8+i%8)&1;if(square_color>=0&&square_color!=c) same=false;square_color=c; }
    }
    return minor<=1 || (!knights&&same);
}
static void pack_board(uint8_t *out,const Position *p) {
    for(int i=0;i<32;i++) out[i]=(uint8_t)(p->b[2*i]|(p->b[2*i+1]<<4));
}
static unsigned remember(const Position *p,bool reset) {
    RepeatKey k={0}; pack_board(k.packed,p); k.turn=p->turn;k.rights=p->rights;k.ep=NO_SQ;
    if(p->ep<64) for(int f=0;f<64;f++) if(p->b[f]==piece(p->turn,PAWN)&&legal(p,(Move){(uint8_t)f,p->ep,0})) {k.ep=p->ep;break;}
    if(reset) history_n=0;
    unsigned n=1;
    for(unsigned i=0;i<history_n;i++) if(!memcmp(&history[i],&k,sizeof k)) n++;
    if(history_n<sizeof history/sizeof history[0]) history[history_n++]=k;
    return n;
}
static void position_init(Position *p) {
    static const uint8_t back[]={ROOK,KNIGHT,BISHOP,QUEEN,KING,BISHOP,KNIGHT,ROOK};
    memset(p,0,sizeof *p);
    for(int i=0;i<8;i++) {p->b[i]=(uint8_t)(back[i]|8);p->b[8+i]=PAWN|8;p->b[48+i]=PAWN;p->b[56+i]=back[i];}
    p->rights=15;p->ep=p->last_from=p->last_to=NO_SQ;remember(p,true);
}
static void evaluate(Position *p,uint8_t previous_rights) {
    bool check=in_check(p,p->turn); if(check) p->event|=E_CHECK;
    unsigned reps=remember(p,p->half==0||p->rights!=previous_rights);
    p->claim=0;
    if(!has_move(p)) p->result=check?(p->turn==WHITE?BLACK_WIN:WHITE_WIN):STALEMATE;
    else if(insufficient(p)) p->result=MATERIAL;
    else if(reps>=5) p->result=FIVEFOLD;
    else if(p->half>=150) p->result=SEVENTYFIVE;
    else if(reps>=3) p->claim=THREEFOLD;
    else if(p->half>=100) p->claim=FIFTY;
}

/* ==================== Bounded Core 1 chess AI ==================== */
/* Single producer (core 0), single consumer (core 1). Only the atomic
 * state and cancel flag cross cores while a job is running. The board
 * and result are copied through release/acquire handoffs. */
enum { AI_IDLE, AI_QUEUED, AI_DONE };
static _Atomic uint32_t ai_state, ai_cancel;
static struct { Position p; Move result; uint8_t level; bool found; } ai_mail;
#define AI_MAX_PLY 8
#define AI_MAX_MOVES 256
#define AI_INF 32000
#define AI_MATE 30000
static struct { Move move[AI_MAX_MOVES]; int16_t order[AI_MAX_MOVES]; } ai_list[AI_MAX_PLY];
static const int ai_value[]={0,100,320,330,500,900,20000};
static uint32_t ai_nodes,ai_limit,ai_rng=0x1493ac5u;
static uint64_t ai_deadline;
static bool ai_abort;
static uint64_t ai_time(void) {
#ifdef PWM_AUDIO_DISABLED
    return 0; /* Desktop simulator uses the node budget alone. */
#else
    return time_us_64();
#endif
}
static bool ai_stop(void) {
    if(atomic_load_explicit(&ai_cancel,memory_order_relaxed) || ai_nodes>=ai_limit || ai_time()>=ai_deadline) ai_abort=true;
    return ai_abort;
}
static uint32_t ai_random(void) {ai_rng^=ai_rng<<13;ai_rng^=ai_rng>>17;ai_rng^=ai_rng<<5;return ai_rng;}
static int ai_eval(const Position *p) {
    int score[2]={0,0};int material=0;
    for(int i=0;i<64;i++) if(p->b[i]&&type(p->b[i])!=KING)material+=ai_value[type(p->b[i])];
    for(int i=0;i<64;i++) {
        int pc=p->b[i];if(!pc)continue;
        int s=color(pc),t=type(pc),x=i%8,y=s==WHITE?7-i/8:i/8;
        int center=14-abs(2*x-7)-abs(2*y-7),v=ai_value[t];
        switch(t) {
            case PAWN:v+=y*9+center*2;break;
            case KNIGHT:v+=center*6;break;
            case BISHOP:v+=center*3+(y>0?12:0);break;
            case ROOK:v+=y==6?20:0;break;
            case QUEEN:v+=center;break;
            case KING:v+=material<2200?center*5:-center*3+(y==0&&(x==6||x==2)?35:0);break;
        }
        score[s]+=v;
    }
    return score[p->turn]-score[1-p->turn];
}
static void ai_add(const Position *p,int f,int t,int ply,unsigned *n) {
    if(t<0||t>=64||*n>=AI_MAX_MOVES)return;
    Move m=move_for(p,f,t);if(!legal(p,m))return;
    /* Search queen promotion first; retain all underpromotions. */
    const uint8_t choices[]={QUEEN,ROOK,BISHOP,KNIGHT};
    bool promotion=m.promo!=0;
    for(int k=0;k<(promotion?4:1)&&*n<AI_MAX_MOVES;k++) {
        if(promotion)m.promo=choices[k];
        int victim=type(p->b[t]),attacker=type(p->b[f]);
        if(attacker==PAWN&&t==p->ep&&f%8!=t%8)victim=PAWN;
        int order=(victim?10000+ai_value[victim]*8-(attacker==KING?1000:ai_value[attacker]):0)+(m.promo?8000+ai_value[m.promo]:0);
        /* King value can exceed int16 range in general, but king capture is illegal. */
        ai_list[ply].move[*n]=m;ai_list[ply].order[*n]=(int16_t)order;(*n)++;
    }
}
static unsigned ai_generate(const Position *p,int ply) {
    unsigned n=0;
    static const int8_t dx[]={1,1,0,-1,-1,-1,0,1},dy[]={0,1,1,1,0,-1,-1,-1};
    static const int8_t kx[]={1,2,2,1,-1,-2,-2,-1},ky[]={2,1,-1,-2,-2,-1,1,2};
    for(int f=0;f<64;f++)if(own(p->b[f],p->turn)) {
        int x=f%8,y=f/8,t=type(p->b[f]);
        if(t==PAWN) {
            int d=p->turn==WHITE?-1:1;
            for(int a=-1;a<=1;a++)if(inside(x+a,y+d))ai_add(p,f,(y+d)*8+x+a,ply,&n);
            if(inside(x,y+2*d))ai_add(p,f,(y+2*d)*8+x,ply,&n);
        }else if(t==KNIGHT) {
            for(int a=0;a<8;a++)if(inside(x+kx[a],y+ky[a]))ai_add(p,f,(y+ky[a])*8+x+kx[a],ply,&n);
        }else {
            for(int a=0;a<8;a++) {
                if((t==ROOK&&(a&1))||(t==BISHOP&&!(a&1)))continue;
                for(int d=1;d<=(t==KING?1:7);d++) {
                    int xx=x+d*dx[a],yy=y+d*dy[a];if(!inside(xx,yy))break;
                    int z=yy*8+xx;ai_add(p,f,z,ply,&n);if(p->b[z])break;
                }
            }
            if(t==KING) {if(x>=2)ai_add(p,f,f-2,ply,&n);if(x<=5)ai_add(p,f,f+2,ply,&n);}
        }
    }
    return n;
}
static Move ai_pick(int ply,unsigned i,unsigned n) {
    unsigned best=i;for(unsigned j=i+1;j<n;j++)if(ai_list[ply].order[j]>ai_list[ply].order[best])best=j;
    Move m=ai_list[ply].move[best];int16_t v=ai_list[ply].order[best];
    ai_list[ply].move[best]=ai_list[ply].move[i];ai_list[ply].order[best]=ai_list[ply].order[i];
    ai_list[ply].move[i]=m;ai_list[ply].order[i]=v;return m;
}
static int ai_search(const Position *p,int depth,int alpha,int beta,int ply,int qleft) {
    ++ai_nodes;if(ai_stop())return 0;
    if(ply>=AI_MAX_PLY-1)return ai_eval(p);
    bool check=in_check(p,p->turn);
    unsigned n=ai_generate(p,ply);
    if(!n)return check?-AI_MATE+ply:0;
    if(p->half>=100||insufficient(p))return 0;
    bool quiet=depth<=0;
    if(quiet&&qleft<=0)return ai_eval(p);
    int best=-AI_INF;
    if(quiet&&!check){best=ai_eval(p);if(best>=beta)return best;if(best>alpha)alpha=best;}
    for(unsigned i=0;i<n;i++) {
        Move m=ai_pick(ply,i,n);
        if(quiet&&!check&&!p->b[m.to]&&!m.promo&&!(type(p->b[m.from])==PAWN&&m.to==p->ep))continue;
        Position q=*p;apply(&q,m);
        int v=-ai_search(&q,depth>0?depth-1:0,-beta,-alpha,ply+1,quiet?qleft-1:qleft);
        if(ai_abort)return 0;
        if(v>best)best=v;
        if(v>alpha)alpha=v;
        if(alpha>=beta)break;
    }
    return best;
}
static bool ai_choose(const Position *p,unsigned level,Move *out) {
    static const uint32_t limits[]={0,1200,12000,65000};
    static const uint32_t times[]={0,180000,650000,1800000};
    ai_nodes=0;ai_limit=limits[level];ai_deadline=ai_time()+times[level];ai_abort=false;
    unsigned n=ai_generate(p,0);if(!n)return false;
    *out=ai_list[0].move[0];
    if(level==1) { /* deliberately imperfect but generally prefers useful moves */
        int best=-AI_INF;
        for(unsigned i=0;i<n;i++) {Move m=ai_list[0].move[i];Position q=*p;apply(&q,m);
            int v=-ai_eval(&q)+(int)(ai_random()%181u)-90;
            if(v>best){best=v;*out=m;}}
        return true;
    }
    int maxdepth=level==2?3:5;
    for(int depth=1;depth<=maxdepth;depth++) {
        /* Prior iteration's principal move is tried first. */
        n=ai_generate(p,0);
        for(unsigned i=0;i<n;i++)if(!memcmp(&ai_list[0].move[i],out,sizeof *out))ai_list[0].order[i]=30000;
        int best=-AI_INF;Move candidate=*out;
        for(unsigned i=0;i<n;i++) {
            if(ai_stop())break;
            Move m=ai_pick(0,i,n);Position q=*p;apply(&q,m);
            int v=-ai_search(&q,depth-1,-AI_INF,-best,1,level==2?1:2);
            if(ai_abort)break;
            if(v>best){best=v;candidate=m;}
        }
        if(ai_abort)break;
        *out=candidate;
        if(best>AI_MATE-AI_MAX_PLY)break;
    }
    return true;
}
/* Called by the existing audio core's foreground loop, never its IRQ. */
bool chess_ai_core1_work(void) {
    if(atomic_load_explicit(&ai_state,memory_order_acquire)!=AI_QUEUED)return false;
    ai_mail.found=!atomic_load_explicit(&ai_cancel,memory_order_relaxed)&&ai_choose(&ai_mail.p,ai_mail.level,&ai_mail.result);
    atomic_store_explicit(&ai_state,AI_DONE,memory_order_release);return true;
}
static void ai_cancel_job(void) {atomic_store_explicit(&ai_cancel,1,memory_order_relaxed);g.bot_job=false;}

/* ==================== Shared console and UART ==================== */
static unsigned buttons(void) {
    unsigned b=0;for(unsigned i=1;i<=5;i++) if(button_pressed(i)) b|=1u<<(i-1);return b;
}
static int me(void) {return g.role==ROLE_JOIN?BLACK:WHITE;}
static void screen_set(ChessScreen s) {
    if(g.screen!=s) {
        g.options=0;
        if(s==CHESS_GAME) {g.slam_active=false;g.gesture_armed=false;g.gesture_blocked=true;g.gesture_falling=false;g.last_slam=0;g.meter=0;g.tilt=0;g.countdown_cue=-1;g.result_overlay=false;g.peer_gone=false;vibration_stop();vibration_set_idle(CHESS_VIB_IDLE_DUTY);g.selected=g.promotion_to=-1;g.targets=0;g.cursor=me()==WHITE?52:12;g.joy_x=g.joy_y=0;g.joy_next=0;g.game_notice=NULL;}
        else if(s==CHESS_GAMEOVER) {g.result_overlay=true;g.countdown_ms=0;audio_countdown_stop();vibration_set_idle(0);}
        else {audio_countdown_stop();vibration_stop();}
        if(s==CHESS_LOBBY) audio_foosball_cue(AUDIO_FB_CONNECTED);
        else if(s!=CHESS_GAME&&s!=CHESS_GAMEOVER) audio_foosball_cue(AUDIO_FB_CLICK);
    }
    g.screen=s;g.dirty=true;
}
static uint32_t make_id(uint32_t now) {
    uint32_t x=now^(++serial_nonce*0x9e3779b9u)^((uint32_t)pot_read(POT_JOY_VERTICAL)<<16);
    x^=x<<13;x^=x>>17;x^=x<<5;return x?x:1;
}
static void put16(uint8_t *p,uint16_t v) {p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8);}
static uint16_t get16(const uint8_t *p) {return (uint16_t)(p[0]|((uint16_t)p[1]<<8));}
static void put32(uint8_t *p,uint32_t v) {put16(p,(uint16_t)v);put16(p+2,(uint16_t)(v>>16));}
static uint32_t get32(const uint8_t *p) {return get16(p)|((uint32_t)get16(p+2)<<16);}
static uint8_t crc8(const uint8_t *p,unsigned n) {
    uint8_t c=0;while(n--) {c^=*p++;for(int i=0;i<8;i++) c=(uint8_t)((c<<1)^((c&0x80)?7:0));}return c;
}
static void tx_pump(void) {
    while(g.tx_pos<g.tx_n) {if(!uart_send(g.tx[g.tx_pos])) return;g.tx_pos++;}g.tx_pos=g.tx_n=0;
}
static void tx_frame(uint8_t *p) {
    if(g.tx_n) return;
    p[P_CRC]=crc8(p,P_CRC);unsigned n=0;g.tx[n++]=FLAG;
    for(unsigned i=0;i<PACKET_LEN;i++) {if(p[i]==FLAG||p[i]==ESC) {g.tx[n++]=ESC;g.tx[n++]=p[i]^0x20;}else g.tx[n++]=p[i];}
    g.tx[n++]=FLAG;g.tx_n=n;g.tx_pos=0;tx_pump();
}
static void send_packet(uint32_t now,bool bye) {
    if(g.tx_n) return;
    uint8_t p[PACKET_LEN]={0};p[P_VER]=VERSION;p[P_ROLE]=bye?g.closing_role:g.role;p[P_STATE]=(uint8_t)g.screen;
    p[P_FLAGS]=bye?F_BYE:(uint8_t)((g.ready?F_READY:0)|(g.retry?F_RETRY:0)|(g.pending?F_REQUEST:0));
    put32(p+P_ID,bye?g.closing_id:g.id);put32(p+P_PEER,bye?g.closing_peer:g.peer);put16(p+P_ROUND,g.round);
    /* Both roles echo the settings; only the host may change them. */
    p[P_TIME_CONTROL]=g.time_index;p[P_INCREMENT]=g.increment_index;
    if(!bye && g.role==ROLE_HOST) {
        const Position *q=&g.p;put16(p+P_PLY,q->ply);put16(p+P_ACK,g.ack);
        p[P_TURN]=q->turn;p[P_RIGHTS]=q->rights;p[P_EP]=q->ep;p[P_HALF]=q->half;p[P_RESULT]=q->result;
        put32(p+P_CLOCK_W,g.clocks[WHITE]);put32(p+P_CLOCK_B,g.clocks[BLACK]);
        p[P_TIME_CONTROL]=g.time_index;p[P_OFFER]=g.offer;p[P_END_REASON]=g.end_reason;p[P_ACK_OK]=g.ack_ok;
        put16(p+P_COUNTDOWN,g.countdown_ms);p[P_SLAM]=g.last_slam;
        p[P_LAST_FROM]=q->last_from;p[P_LAST_TO]=q->last_to;p[P_EVENT]=q->event;p[P_CLAIM]=q->claim;pack_board(p+P_BOARD,q);
    } else if(!bye && g.pending) {
        put16(p+P_PLY,g.pending_ply);put16(p+P_REQ,g.request_id);p[P_KIND]=g.request_kind;
        p[P_FROM]=g.request.from;p[P_TO]=g.request.to;p[P_PROMO]=g.request.promo;p[P_SLAM]=g.request_slam;
    }
    g.last_tx=now;tx_frame(p);
}
static void gesture_cancel(void) {
    g.gesture_armed=false;g.gesture_falling=false;g.gesture_peak=0;
    g.gesture_blocked=true;
}
static void clear_selection(void) {gesture_cancel();g.selected=g.promotion_to=-1;g.targets=0;g.dirty=true;}
static void invalid_move(void) {
    g.game_notice="Invalid";g.dirty=true;
    vibration_play(VIB_DAMAGE,100,CHESS_VIB_HARD_MS);
    audio_foosball_kick(0);
}
static void select_feedback(void) {
    vibration_play(VIB_ASTEROID,100,CHESS_VIB_LIGHT_MS);
    audio_foosball_cue(AUDIO_FB_CLICK);
}
static void feedback(bool terminal,uint8_t event) {
    if(terminal) {
        vibration_play(VIB_EXPLOSION,100,CHESS_VIB_END_MS);
        audio_foosball_cue(g.p.result>=STALEMATE?AUDIO_FB_CONNECTED:
            ((g.p.result==WHITE_WIN)==(me()==WHITE)?AUDIO_FB_WIN:AUDIO_FB_LOSE));
    }else if(event&E_MOVE) {
        vibration_play(VIB_LAUNCH,100,CHESS_VIB_MEDIUM_MS);
        if(event&E_CAPTURE)audio_foosball_kick(75);
        else if(event&E_PAWN)audio_foosball_bounce(10);
        else audio_foosball_bounce(90);
        if(event&E_CHECK)audio_foosball_cue(AUDIO_FB_READY);
    }
}
/* Slide 1 rests at 10000; pulling toward zero charges the impact. */
static uint8_t slam_read(void) {
    unsigned raw=pot_read(CHESS_SLAM_POT);if(raw>10000u)raw=10000u;
    unsigned pull=10000u-raw;
    return pull<=1000u?0:(uint8_t)((pull-1000u)*255u/9000u);
}
static unsigned slam_land_ms(void) {return 170u+80u*g.last_slam/255u;}
static unsigned slam_total_ms(void) {return slam_land_ms()+(g.last_slam?110u+250u*g.last_slam/255u:35u);}
static void slam_begin(uint8_t strength) {
    g.last_slam=strength;g.slam_active=true;g.slam_landed=false;
    g.slam_at=g.now;g.dirty=true;
}
static void slam_tick(void) {
    if(g.screen!=CHESS_GAME&&g.screen!=CHESS_GAMEOVER)return;
    if(g.slam_active) {
        uint32_t age=g.now-g.slam_at;
        if(age>=slam_land_ms()&&!g.slam_landed) {
            g.slam_landed=true;
            if(g.last_slam) {
                audio_chess_slam(g.last_slam);
                vibration_play(VIB_LAUNCH,100,40u+g.last_slam*230u/255u);
            } else if(g.p.event&E_MOVE) feedback(false,g.p.event);
        }
        if(age>=slam_total_ms()) {
            g.slam_active=false;g.dirty=true;
            if(g.p.result)feedback(true,0);
        }
    }
    if(g.now-g.last_frame>=CHESS_ANIM_FRAME_MS) {
        int target=chess_3d_enabled?((g.slam_active&&!g.slam_landed?1-g.p.turn:g.p.turn)==me()?16:-16):0;
        int delta=target-g.tilt;
        if(delta) {g.tilt+=delta>3?3:delta< -3?-3:delta;g.dirty=true;}
        if(g.slam_active)g.dirty=true;
        uint8_t meter=g.screen==CHESS_GAME&&g.p.turn==me()?(g.gesture_armed?g.gesture_peak:slam_read())/16u:0;
        if(meter!=g.meter){g.meter=meter;g.dirty=true;}
    }
}
static void finish_match(void) {
    ai_cancel_job();g.offer=0;g.p.claim=0;g.retry=g.other_retry=false;
    clear_selection();screen_set(CHESS_GAMEOVER);if(!g.slam_active)feedback(true,0);
}
/* A bare king cannot ever deliver mate. Also detect the standard dead
 * positions already supported by the move engine. */
static bool cannot_mate(int side) {
    for(int i=0;i<64;i++)if(own(g.p.b[i],side)&&type(g.p.b[i])!=KING)return insufficient(&g.p);
    return true;
}
static void clock_update(uint32_t now) {
    uint32_t dt=now-g.clock_at;g.clock_at=now;
    if(g.screen!=CHESS_GAME||g.role!=ROLE_HOST||g.p.result)return;
    if(g.countdown_ms) {
        uint16_t old=g.countdown_ms;
        g.countdown_ms=dt>=old?0:(uint16_t)(old-dt);
        if((old+999u)/1000u!=(g.countdown_ms+999u)/1000u)g.dirty=true;
        if(g.countdown_ms)return;
        dt-=old; /* only charge time elapsed AFTER the countdown */
        g.last_tx=now-NET_MS;
    }
    if(!g.time_index)return;
    unsigned side=g.p.turn;uint32_t old=g.clocks[side];
    g.clocks[side]=dt>=old?0:old-dt;
    if((old+999)/1000!=(g.clocks[side]+999)/1000)g.dirty=true;
    if(!g.clocks[side]) {
        g.end_reason=END_FLAG;g.p.event=0;
        g.p.result=cannot_mate(1-side)?FLAG_DRAW:(side==WHITE?BLACK_WIN:WHITE_WIN);
        finish_match();g.last_tx=now-NET_MS;
    }
}
static bool commit_action(int actor,uint8_t kind,Move m,uint8_t slam) {
    if(g.p.result||g.countdown_ms)return false;
    if(kind==REQ_OFFER) {
        if(g.offer)return false;
        g.offer=(uint8_t)(actor+1);
        if(g.bot&&actor==WHITE) {
            int score=ai_eval(&g.p);if(g.p.turn!=BLACK)score=-score;
            if(score<=-100||(g.p.ply>=40&&abs(score)<=35)) {
                g.p.result=AGREED;g.p.event=0;finish_match();return true;
            }
            g.offer=0;g.game_notice="CPU declined";
        }else g.game_notice=NULL;
        g.dirty=true;return true;
    }
    if(kind==REQ_ACCEPT||kind==REQ_DECLINE) {
        if(!g.offer||g.offer==actor+1)return false;
        g.offer=0;
        if(kind==REQ_ACCEPT){g.p.result=AGREED;g.p.event=0;finish_match();}
        else {g.game_notice="Draw declined";g.dirty=true;}
        return true;
    }
    if(kind==REQ_RESIGN) {
        g.p.result=actor==WHITE?BLACK_WIN:WHITE_WIN;g.end_reason=END_RESIGN;g.p.event=0;finish_match();return true;
    }
    if(kind==REQ_GIFT) {
        if(!g.time_index)return false;
        uint32_t *clock=&g.clocks[1-actor];*clock=*clock>CLOCK_MAX_MS-GIFT_MS?CLOCK_MAX_MS:*clock+GIFT_MS;
        g.game_notice="Time added";g.dirty=true;return true;
    }
    if(actor!=g.p.turn)return false;
    if(kind==REQ_DRAW) {if(!g.p.claim)return false;g.p.result=g.p.claim;g.p.claim=0;g.p.event=0;}
    else if(kind==REQ_MOVE&&legal(&g.p,m)) {
        if(g.offer&&g.offer!=actor+1)g.offer=0; /* playing declines an opponent's offer */
        uint8_t rights=g.p.rights;apply(&g.p,m);evaluate(&g.p,rights);slam_begin(slam);
        if(g.time_index) {
            uint32_t bonus=(uint32_t)increment_choices[g.increment_index]*1000u;
            uint32_t *clock=&g.clocks[actor];
            *clock=*clock>CLOCK_MAX_MS-bonus?CLOCK_MAX_MS:*clock+bonus;
        }
    }else return false;
    clear_selection();g.game_notice=NULL;
    if(g.p.result)finish_match();else if(!g.slam_active)feedback(false,g.p.event);
    return true;
}
static bool commit(uint8_t kind,Move m) {return commit_action(g.p.turn,kind,m,0);}
static void request_action_strength(uint8_t kind,Move m,uint32_t now,uint8_t slam) {
    if(g.pending||g.p.result||((kind==REQ_MOVE||kind==REQ_DRAW)&&g.p.turn!=me()))return;
    if(kind!=REQ_MOVE)slam=0;
    if(g.role==ROLE_HOST) {if(!commit_action(me(),kind,m,slam))invalid_move();}
    else {
        g.request_id++;if(!g.request_id)g.request_id++;
        g.pending=true;g.pending_ply=g.p.ply;g.request_kind=kind;g.request=m;g.request_slam=slam;
        if(kind==REQ_MOVE||kind==REQ_DRAW)clear_selection();
        g.game_notice="Sending";
    }
    g.last_tx=now-NET_MS;g.dirty=true;
}
static void request_action(uint8_t kind,Move m,uint32_t now) {
    request_action_strength(kind,m,now,0);
}
static void start_match(uint32_t now) {
    g.countdown_ms=CHESS_COUNTDOWN_MS;g.clock_at=now;
    ai_cancel_job();position_init(&g.p);++g.round;g.request_id=g.ack=0;g.pending=false;g.ack_ok=false;
    g.offer=g.end_reason=g.options=0;
    g.clocks[0]=g.clocks[1]=(uint32_t)time_choices[g.time_index]*60000u;
    g.ready=g.other_ready=g.retry=g.other_retry=false;screen_set(CHESS_GAME);
}
static void search_start(uint8_t role,uint32_t now) {
    g.bot=0;g.role=role;g.id=make_id(now);g.peer=0;g.round=0;g.request_id=g.ack=0;g.pending=false;
    g.ready=g.other_ready=g.retry=g.other_retry=false;g.last_rx=now;g.last_tx=now-HELLO_MS;g.notice=NULL;
    g.rx_n=0;g.rx_started=g.rx_escape=g.rx_bad=false;screen_set(role==ROLE_HOST?CHESS_HOST:CHESS_JOIN);
}
static void return_menu(uint32_t now,const char *why,bool notify) {
    ai_cancel_job();
    if(notify&&!g.bot&&g.role&&g.peer) {g.closing_id=g.id;g.closing_peer=g.peer;g.closing_role=g.role;g.closing_until=now+650u;g.last_tx=now-NET_MS;}
    g.bot=0;g.peer_gone=false;g.role=ROLE_NONE;g.id=g.peer=0;g.pending=false;g.ready=g.other_ready=g.retry=g.other_retry=false;
    g.notice=why;screen_set(CHESS_MENU);
}
static bool snapshot(const uint8_t *p,Position *q) {
    memset(q,0,sizeof *q);
    for(int i=0;i<64;i++) {uint8_t v=(p[P_BOARD+i/2]>>((i&1)*4))&15u;if(v==8||type(v)>KING) return false;q->b[i]=v;}
    q->ply=get16(p+P_PLY);q->turn=p[P_TURN];q->rights=p[P_RIGHTS];q->ep=p[P_EP];q->half=p[P_HALF];q->result=p[P_RESULT];
    q->last_from=p[P_LAST_FROM];q->last_to=p[P_LAST_TO];q->event=p[P_EVENT];q->claim=p[P_CLAIM];
    if(q->turn>1||q->rights>15||q->result>FLAG_DRAW||(q->ep!=NO_SQ&&(q->ep>=64||(q->ep/8!=2&&q->ep/8!=5)))||
       (q->last_from>=64&&q->last_from!=NO_SQ)||(q->last_to>=64&&q->last_to!=NO_SQ)||
       (q->claim!=0&&q->claim!=THREEFOLD&&q->claim!=FIFTY)) return false;
    int wk=0,bk=0;for(int i=0;i<64;i++) {wk+=q->b[i]==KING;bk+=q->b[i]==(KING|8);}return wk==1&&bk==1;
}
static void receive_packet(const uint8_t *p,uint32_t now) {
    if(g.bot||g.peer_gone||!g.role||p[P_VER]!=VERSION||crc8(p,P_CRC)!=p[P_CRC]) return;
    uint8_t role=p[P_ROLE],state=p[P_STATE],flags=p[P_FLAGS];uint32_t id=get32(p+P_ID),peer=get32(p+P_PEER);
    if(!id||role!=(g.role==ROLE_HOST?ROLE_JOIN:ROLE_HOST)||(g.peer&&g.peer!=id)) return;
    if(flags&F_BYE) {
        if(g.peer==id&&peer==g.id) {
            if(g.screen==CHESS_GAMEOVER) {g.peer_gone=true;g.retry=g.other_retry=false;g.dirty=true;}
            else return_menu(now,"Opponent left",false);
        }
        return;
    }
    if(state!=CHESS_HOST&&state!=CHESS_JOIN&&state!=CHESS_LOBBY&&state!=CHESS_GAME&&state!=CHESS_GAMEOVER) return;
    if(peer&&peer!=g.id) return;
    bool searching=g.screen==CHESS_HOST||g.screen==CHESS_JOIN;
    if(searching) {
        if(state!=(g.role==ROLE_HOST?CHESS_JOIN:CHESS_HOST)&&!(state==CHESS_LOBBY&&peer==g.id)) return;
        if(!g.peer) {g.peer=id;g.last_tx=now-HELLO_MS;}
        if(peer==g.id) {screen_set(CHESS_LOBBY);g.last_tx=now-NET_MS;}
    } else if(peer!=g.id) return;
    g.last_rx=now;uint16_t round=get16(p+P_ROUND);
    if(round==g.round&&g.screen==CHESS_LOBBY&&state==CHESS_LOBBY) {
        uint8_t ti=p[P_TIME_CONTROL],inc=p[P_INCREMENT];
        if(ti>=sizeof time_choices||inc>=sizeof increment_choices||(!ti&&inc))return;
        if(g.role==ROLE_JOIN&&(g.time_index!=ti||g.increment_index!=inc)) {
            g.time_index=ti;g.increment_index=inc;
            /* Readiness is consent to these exact settings. */
            g.ready=false;g.dirty=true;g.last_tx=now-NET_MS;
        }
        bool v=(flags&F_READY)!=0&&ti==g.time_index&&inc==g.increment_index;
        if(v!=g.other_ready)g.dirty=true;
        g.other_ready=v;
    }
    if(round==g.round&&g.screen==CHESS_GAMEOVER&&state==CHESS_GAMEOVER) {
        bool v=(flags&F_RETRY)!=0;if(v!=g.other_retry)g.dirty=true;g.other_retry=v;
    }
    if(g.role==ROLE_HOST) {
        if(round!=g.round||g.screen!=CHESS_GAME||state!=CHESS_GAME||!(flags&F_REQUEST)) return;
        uint16_t req=get16(p+P_REQ);
        if(!req||req==g.ack) return;
        /* Request ID advances once; ply binds the action to the exact board. */
        uint16_t next=(uint16_t)(g.ack+1);if(!next)next=1;if(req!=next)return;
        g.ack=req;g.ack_ok=false;
        uint8_t kind=p[P_KIND];
        if((kind!=REQ_MOVE&&kind!=REQ_DRAW)||get16(p+P_PLY)==g.p.ply)
            g.ack_ok=commit_action(BLACK,kind,(Move){p[P_FROM],p[P_TO],p[P_PROMO]},p[P_SLAM]);
        g.last_tx=now-NET_MS;return;
    }
    if(state!=CHESS_GAME&&state!=CHESS_GAMEOVER) return;
    bool next=(uint16_t)(g.round+1)==round&&(g.screen==CHESS_LOBBY||g.screen==CHESS_GAMEOVER);
    if(!next&&(round!=g.round||(g.screen!=CHESS_GAME&&g.screen!=CHESS_GAMEOVER))) return;
    if(p[P_TIME_CONTROL]>=sizeof time_choices||p[P_INCREMENT]>=sizeof increment_choices||(!p[P_TIME_CONTROL]&&p[P_INCREMENT])||p[P_OFFER]>2||p[P_END_REASON]>END_FLAG||get32(p+P_CLOCK_W)>CLOCK_MAX_MS||get32(p+P_CLOCK_B)>CLOCK_MAX_MS)return;
    uint16_t cd=get16(p+P_COUNTDOWN);
    Position q;if(!snapshot(p,&q)||(state==CHESS_GAME)!=(q.result==LIVE)||cd>CHESS_COUNTDOWN_MS||(cd&&(q.ply||q.result)))return;
    if(!next&&cd>g.countdown_ms)return;
    if(!next&&(q.ply<g.p.ply||(g.p.result&&!q.result)))return;
    if(next) {g.round=round;g.ready=g.other_ready=g.retry=g.other_retry=false;g.pending=false;g.request_id=g.ack=0;screen_set(CHESS_GAME);}
    if((g.countdown_ms+999u)/1000u!=(cd+999u)/1000u)g.dirty=true;
    g.countdown_ms=cd;
    bool moved=next?q.ply!=0:q.ply!=g.p.ply;
    bool ended=q.result&&(next||!g.p.result);
    bool changed=next||moved||ended;
    if(g.offer!=p[P_OFFER]||g.time_index!=p[P_TIME_CONTROL])g.dirty=true;
    for(int i=0;i<2;i++){uint32_t v=get32(p+(i?P_CLOCK_B:P_CLOCK_W));if((g.clocks[i]+999)/1000!=(v+999)/1000)g.dirty=true;g.clocks[i]=v;}
    g.offer=p[P_OFFER];g.time_index=p[P_TIME_CONTROL];g.increment_index=p[P_INCREMENT];g.end_reason=p[P_END_REASON];
    g.p=q;
    if(moved&&q.last_to<64&&q.last_from<64&&(q.event&E_MOVE))slam_begin(p[P_SLAM]);
    if(changed) {clear_selection();g.game_notice=NULL;}
    if(g.pending&&get16(p+P_ACK)==g.request_id) {
        if(!p[P_ACK_OK])invalid_move();else if(!moved&&!ended)g.game_notice=NULL;
        g.pending=false;g.dirty=true;
    }
    if(ended) {g.retry=g.other_retry=false;screen_set(CHESS_GAMEOVER);}
    if((moved||ended)&&!g.slam_active) feedback(ended,q.event);
}
static void rx_pump(uint32_t now) {
    for(unsigned budget=0;budget<512&&uart_available();budget++) {
        int v=uart_receive();if(v<0)break;uint8_t b=(uint8_t)v;
        if(b==FLAG) {if(g.rx_started&&!g.rx_bad&&!g.rx_escape&&g.rx_n==PACKET_LEN)receive_packet(g.rx,now);
            g.rx_started=true;g.rx_n=0;g.rx_bad=g.rx_escape=false;continue;}
        if(!g.rx_started||g.rx_bad)continue;
        if(g.rx_escape) {b^=0x20;g.rx_escape=false;}else if(b==ESC){g.rx_escape=true;continue;}
        if(g.rx_n<PACKET_LEN)g.rx[g.rx_n++]=b;else g.rx_bad=true;
    }
}

/* ==================== Local input ==================== */
static int to_view(int s) {return me()==BLACK?63-s:s;}
static int joy_axis(int p,bool invert) {int v=(int)pot_read(p);int d=v<3500?-1:v>6500?1:0;return invert?-d:d;}
static const uint8_t promos[]={QUEEN,ROOK,BISHOP,KNIGHT};
static void joystick(uint32_t now) {
    int x=joy_axis(POT_JOY_HORIZONTAL,CHESS_JOY_INVERT_HORIZONTAL),y=joy_axis(POT_JOY_VERTICAL,CHESS_JOY_INVERT_VERTICAL);
    if(!x&&!y){g.joy_x=g.joy_y=0;return;}
    bool first=x!=g.joy_x||y!=g.joy_y;
    if(!first&&(int32_t)(now-g.joy_next)<0)return;
    g.joy_x=x;g.joy_y=y;g.joy_next=now+(first?CHESS_JOY_REPEAT_DELAY_MS:CHESS_JOY_REPEAT_MS);
    if(g.promotion_to>=0) {g.promotion_index=(g.promotion_index+(x?x:y)+4)%4;g.dirty=true;select_feedback();return;}
    int v=to_view(g.cursor),nx=v%8+x,ny=v/8+y;
    if(inside(nx,ny)){g.cursor=to_view(ny*8+nx);g.dirty=true;if(g.selected>=0&&g.p.turn==me()&&!g.pending)select_feedback();}
}
static void select_square(int s) {
    g.selected=s;g.targets=0;g.game_notice=NULL;select_feedback();
    for(int t=0;t<64;t++) if(legal(&g.p,move_for(&g.p,s,t)))g.targets|=UINT64_C(1)<<t;
    g.dirty=true;
}
static bool gesture_candidate(Move *out) {
    if(g.selected<0)return false;
    if(g.promotion_to>=0) {
        *out=(Move){(uint8_t)g.selected,(uint8_t)g.promotion_to,promos[g.promotion_index]};
    } else {
        if(!(g.targets&(UINT64_C(1)<<g.cursor)))return false;
        *out=move_for(&g.p,g.selected,g.cursor);
    }
    return legal(&g.p,*out);
}
/* Return true while a gesture owns the cursor, including its release frame. */
static bool gesture_input(uint32_t now) {
    uint8_t pull=slam_read();
    if(g.gesture_blocked) {
        if(pull<=CHESS_SLAM_REST)g.gesture_blocked=false;
        return false;
    }
    if(!g.gesture_armed) {
        if(pull<CHESS_SLAM_ARM)return false;
        Move m;
        if(!gesture_candidate(&m)){gesture_cancel();return false;}
        g.gesture_move=m;g.gesture_armed=true;g.gesture_peak=pull;
        g.gesture_peak_at=now;g.gesture_falling=false;g.game_notice=NULL;g.dirty=true;
        return true;
    }
    /* Freeze the chosen destination and promotion choice while charging. */
    if(!legal(&g.p,g.gesture_move)){gesture_cancel();g.dirty=true;return true;}
    if(!g.gesture_falling) {
        if(pull>g.gesture_peak)g.gesture_peak=pull;
        unsigned hysteresis=4u+g.gesture_peak/20u;
        if((unsigned)pull+hysteresis>=g.gesture_peak)g.gesture_peak_at=now;
        else g.gesture_falling=true;
    }
    if(g.gesture_falling) {
        uint32_t elapsed=now-g.gesture_peak_at;
        /* Never accept a slow release, even if its last few samples are fast. */
        if(pull<=CHESS_SLAM_REST) {
            Move m=g.gesture_move;uint8_t strength=g.gesture_peak;
            bool fast=elapsed<=CHESS_SLAM_RELEASE_MS;
            gesture_cancel();g.dirty=true;
            if(fast) {
                if(m.promo&&g.promotion_to<0) {
                    g.promotion_to=m.to;g.promotion_index=0;select_feedback();
                    g.game_notice="Choose promo";
                } else request_action_strength(REQ_MOVE,m,now,strength);
            } else g.game_notice="Slam canceled";
            return true;
        }
        if(elapsed>CHESS_SLAM_RELEASE_MS) {
            gesture_cancel();g.game_notice="Slam canceled";g.dirty=true;
        }
    }
    return true;
}
static void game_input(unsigned pressed,uint32_t now) {
    if(g.pending||g.p.turn!=me()) {gesture_cancel();joystick(now);return;}
    if(pressed&BT2) {gesture_cancel();if(g.promotion_to>=0) {g.promotion_to=-1;g.dirty=true;}else clear_selection();return;}
    if(gesture_input(now))return;
    joystick(now);
    if(g.promotion_to>=0) {
        if(pressed&BT4)request_action(REQ_MOVE,(Move){(uint8_t)g.selected,(uint8_t)g.promotion_to,promos[g.promotion_index]},now);
        return;
    }
    if((pressed&BT5)&&g.p.claim){request_action(REQ_DRAW,(Move){0,0,0},now);return;}
    int s=g.cursor;
    if(!(pressed&BT4))return;
    if(own(g.p.b[s],me())) {if(s==g.selected)clear_selection();else select_square(s);return;}
    if(g.selected<0||!(g.targets&(UINT64_C(1)<<s))){invalid_move();return;}
    Move m=move_for(&g.p,g.selected,s);
    if(m.promo) {g.promotion_to=s;g.promotion_index=0;g.dirty=true;select_feedback();}
    else request_action(REQ_MOVE,m,now);
}

static void options_input(unsigned pressed,uint32_t now) {
    Move none={0,0,0};
    if(pressed&BT3){g.options=g.options==1?0:1;g.dirty=true;return;}
    if(g.options==2){if((pressed&BT4)&&!g.pending){g.options=0;request_action(REQ_RESIGN,none,now);}return;}
    if(pressed&BT5){chess_set_3d_enabled(!chess_get_3d_enabled());g.dirty=true;return;}
    if(g.pending)return;
    if(g.options==3){
        bool incoming=g.offer&&g.offer!=me()+1;
        bool claim=g.p.claim&&g.p.turn==me();
        if(pressed&BT1){
            if(g.offer==me()+1){g.game_notice="Offer pending";g.options=1;g.dirty=true;return;}
            g.options=0;request_action(incoming?REQ_ACCEPT:REQ_OFFER,none,now);
        }else if(pressed&BT2){
            if(incoming){g.options=0;request_action(REQ_DECLINE,none,now);}
            else if(claim){g.options=0;request_action(REQ_DRAW,none,now);}
            else {g.options=1;g.dirty=true;}
        }else if((pressed&BT4)&&claim){g.options=0;request_action(REQ_DRAW,none,now);}
        return;
    }
    if(pressed&BT1){
        if((g.offer&&g.offer!=me()+1)||(g.p.claim&&g.p.turn==me())){g.options=3;g.dirty=true;return;}
        if(g.offer==me()+1){g.game_notice="Offer pending";g.dirty=true;return;}
        g.options=0;request_action(REQ_OFFER,none,now);
    }else if(pressed&BT2){g.options=2;g.dirty=true;}
    else if(pressed&BT4){if(!g.time_index){g.game_notice="Untimed match";g.dirty=true;return;}g.options=0;request_action(REQ_GIFT,none,now);}
}
static void bot_start(unsigned level,uint32_t now) {
    g.bot=(uint8_t)level;g.role=ROLE_HOST;g.peer=0;g.id=make_id(now);g.round=0;
    g.notice=NULL;start_match(now);
}
static void bot_update(uint32_t now) {
    uint32_t state=atomic_load_explicit(&ai_state,memory_order_acquire);
    if(state==AI_DONE) {
        bool accept=g.bot_job&&g.bot&&g.screen==CHESS_GAME&&g.p.turn==BLACK;
        if(accept&&now-g.bot_started<CHESS_BOT_MIN_MS)return;
        Move m=ai_mail.result;bool found=ai_mail.found;
        g.bot_job=false;atomic_store_explicit(&ai_state,AI_IDLE,memory_order_release);
        if(accept){
            if(g.p.claim&&ai_eval(&g.p)<-150)commit(REQ_DRAW,(Move){0,0,0});
            else if(found&&legal(&g.p,m))commit(REQ_MOVE,m);
        }
        state=AI_IDLE;
    }
    if(!g.bot||g.screen!=CHESS_GAME||g.countdown_ms||g.p.turn!=BLACK||state!=AI_IDLE)return;
    ai_mail.p=g.p;ai_mail.level=g.bot;g.bot_job=true;g.bot_started=now;
    atomic_store_explicit(&ai_cancel,0,memory_order_relaxed);
    atomic_store_explicit(&ai_state,AI_QUEUED,memory_order_release);g.dirty=true;
#ifdef PWM_AUDIO_DISABLED
    chess_ai_core1_work(); /* desktop-only fallback; hardware always uses Core 1 */
#endif
}

/* ==================== 320 x 240 LCD rendering ==================== */
/* Small raster chess symbols from DejaVu Sans glyphs; no runtime font support required. */
static const uint32_t sprites[6][3][22]={
    {
        {0x001e00u,0x003f00u,0x003f00u,0x003f00u,0x003f80u,0x007fc0u,0x007fc0u,0x00ffc0u,0x00ffc0u,0x00ffc0u,0x00ffc0u,0x00ffe0u,0x01fff0u,0x03fff8u,0x07fff8u,0x07fffcu,0x07fffcu,0x07fffcu,0x07fffcu,0x07fffcu,0x07fffcu,0x000000u},
        {0x000000u,0x000c00u,0x001e00u,0x001e00u,0x000e00u,0x001f00u,0x003f80u,0x003f80u,0x007f80u,0x007f80u,0x003f80u,0x003180u,0x007fc0u,0x00ffe0u,0x01fff0u,0x03fff0u,0x030018u,0x03fff8u,0x03fff8u,0x030018u,0x000000u,0x000000u},
        {0x000000u,0x000000u,0x000000u,0x001000u,0x000800u,0x001000u,0x002000u,0x002000u,0x004000u,0x004000u,0x002000u,0x002100u,0x004000u,0x008000u,0x010000u,0x020000u,0x020010u,0x020000u,0x020000u,0x020010u,0x000000u,0x000000u},
    },
    {
        {0x000c00u,0x001e00u,0x003f00u,0x007fc0u,0x00ffe0u,0x00fff0u,0x01fff8u,0x01fffcu,0x01fffeu,0x01fffeu,0x01fffcu,0x01ff80u,0x01ffc0u,0x01ffe0u,0x01fff0u,0x01fff0u,0x01fff0u,0x03fff8u,0x03fff8u,0x07fffcu,0x07fffcu,0x07fffcu},
        {0x000000u,0x000c00u,0x000e00u,0x001e00u,0x005fc0u,0x005f60u,0x005ff0u,0x009df8u,0x009f9cu,0x00cf6cu,0x00ef00u,0x00e700u,0x00f380u,0x00f9c0u,0x00fce0u,0x00ffe0u,0x00ffe0u,0x000000u,0x01fff0u,0x000000u,0x03fff8u,0x000000u},
        {0x000000u,0x000000u,0x000000u,0x001000u,0x005000u,0x005040u,0x005000u,0x009100u,0x009010u,0x008848u,0x008800u,0x008400u,0x008200u,0x008100u,0x008080u,0x008000u,0x008000u,0x000000u,0x010000u,0x000000u,0x020000u,0x000000u},
    },
    {
        {0x001e00u,0x003f00u,0x003f00u,0x003f00u,0x007f00u,0x00ff80u,0x00ffc0u,0x00ffc0u,0x00ffc0u,0x00ffc0u,0x00ffc0u,0x00ffc0u,0x00ff80u,0x007f80u,0x007f80u,0x007f80u,0x00ffc0u,0x01ffe0u,0x03ffe0u,0x03fff0u,0x03fff0u,0x03fff0u},
        {0x000000u,0x000c00u,0x001e00u,0x001e00u,0x001e00u,0x003e00u,0x007f00u,0x007380u,0x004080u,0x004180u,0x007380u,0x007f00u,0x003f00u,0x003f00u,0x003f00u,0x003300u,0x003f00u,0x007f80u,0x00ffc0u,0x0180c0u,0x01ffe0u,0x000000u},
        {0x000000u,0x000000u,0x000000u,0x001000u,0x001000u,0x002000u,0x004000u,0x004200u,0x004080u,0x004100u,0x004200u,0x004000u,0x002000u,0x002000u,0x002000u,0x002200u,0x002000u,0x004000u,0x008000u,0x010080u,0x010000u,0x000000u},
    },
    {
        {0x07fffcu,0x07fffcu,0x07fffcu,0x07fffcu,0x03fff8u,0x01fff0u,0x01fff0u,0x01ffe0u,0x00ffe0u,0x00ffe0u,0x00ffe0u,0x00ffe0u,0x00ffe0u,0x00ffe0u,0x01fff0u,0x01fff0u,0x01fff0u,0x07fffcu,0x07fffcu,0x07fffcu,0x07fffcu,0x000000u},
        {0x000000u,0x03ce78u,0x03ce78u,0x01fff0u,0x00ff60u,0x00df60u,0x00ffc0u,0x007fc0u,0x007fc0u,0x007fc0u,0x007fc0u,0x007fc0u,0x007fc0u,0x007fc0u,0x007fc0u,0x00ffe0u,0x008020u,0x008020u,0x03fff8u,0x03fff8u,0x000000u,0x000000u},
        {0x000000u,0x000000u,0x000000u,0x010000u,0x008040u,0x009040u,0x008000u,0x004000u,0x004000u,0x004000u,0x004000u,0x004000u,0x004000u,0x004000u,0x004000u,0x008000u,0x008020u,0x008020u,0x020000u,0x020000u,0x000000u,0x000000u},
    },
    {
        {0x000f00u,0x00fff0u,0x01fff8u,0x01fff8u,0x0fffffu,0x0fffffu,0x0fffffu,0x0fffffu,0x07fffeu,0x07fffcu,0x03fffcu,0x03fffcu,0x03fffcu,0x01fff8u,0x01fff8u,0x01fff8u,0x01fff8u,0x01fff8u,0x01fff8u,0x01fff8u,0x01fff8u,0x01fff8u},
        {0x000000u,0x000600u,0x004e60u,0x00e670u,0x00e660u,0x06666eu,0x07664eu,0x022644u,0x0326c8u,0x0136c8u,0x01b6d8u,0x01b6d8u,0x00fff0u,0x00fff0u,0x00fff0u,0x008030u,0x00fff0u,0x00fff0u,0x00fff0u,0x008030u,0x00fff0u,0x000000u},
        {0x000000u,0x000000u,0x000000u,0x008440u,0x008440u,0x044448u,0x044448u,0x022444u,0x022488u,0x012488u,0x012490u,0x012490u,0x008000u,0x008000u,0x008000u,0x008020u,0x008000u,0x008000u,0x008000u,0x008020u,0x008000u,0x000000u},
    },
    {
        {0x001e00u,0x001e00u,0x007f80u,0x007f80u,0x007f80u,0x001e00u,0x031e30u,0x07fff8u,0x0ffffcu,0x0ffffcu,0x0ffffcu,0x07fff8u,0x03fff0u,0x01ffe0u,0x01ffe0u,0x00ffc0u,0x00ffc0u,0x01ffe0u,0x03fff0u,0x07fff8u,0x0ffffcu,0x0ffffcu},
        {0x000000u,0x000c00u,0x000c00u,0x003f00u,0x000c00u,0x000c00u,0x000c00u,0x030c30u,0x07fff8u,0x067f98u,0x073f38u,0x039e70u,0x01cce0u,0x00ffc0u,0x000000u,0x007f80u,0x007f80u,0x00ffc0u,0x000000u,0x03fff0u,0x07fff8u,0x000000u},
        {0x000000u,0x000000u,0x000000u,0x002000u,0x000800u,0x000800u,0x000800u,0x020820u,0x040000u,0x044010u,0x042020u,0x021040u,0x010880u,0x008000u,0x000000u,0x004000u,0x004000u,0x008000u,0x000000u,0x020000u,0x040000u,0x000000u},
    },
};
#define C_BG 0x18e3
#define C_PANEL 0x29a6
#define C_LINE 0x6b8c
#define C_TEXT 0xffdf
#define C_MUTED 0xbdf6
#define C_GOLD 0xe6a7
#define C_LIGHT 0xef19
#define C_DARK 0x83c8
#define C_LAST_LIGHT 0xe691
#define C_LAST_DARK 0xa52c
#define C_SELECTED 0x6d8c
#define C_CURSOR 0x07ff
#define C_CHECK RGB565(215,75,75)
#define C_INK 0x18c3
#define C_IVORY 0xffff
#define BX 14
#define BY 7
#define SQ 26
#define BS (SQ*8)
#define SX 231

static int text_width(const char *s,int scale) {return (int)strlen(s)*CHESS_TEXT_ADVANCE*scale;}
static void center(int y,const char *s,uint16_t c,int scale) {
    int x=(W-text_width(s,scale))/2;lcd_draw_text(x<0?0:x,y,s,c,scale);
}
static void outline(int x,int y,int w,int h,uint16_t c) {
    lcd_line(x,y,x+w-1,y,c);lcd_line(x,y+h-1,x+w-1,y+h-1,c);
    lcd_line(x,y,x,y+h-1,c);lcd_line(x+w-1,y,x+w-1,y+h-1,c);
}
static void panel(int x,int y,int w,int h) {lcd_fill_rect(x,y,w,h,C_PANEL);outline(x,y,w,h,C_LINE);}
static void sprite(int x,int y,int pc,int scale) {
    if(!pc)return;
    uint16_t colors[]={color(pc)==WHITE?C_INK:C_IVORY,color(pc)==WHITE?C_IVORY:C_INK,color(pc)==WHITE?RGB565(194,177,145):RGB565(100,119,129)};
    for(int layer=0;layer<3;layer++)for(int r=0;r<22;r++) {
        uint32_t bits=sprites[type(pc)-1][layer][r];
        for(int c=0;c<22;) {
            if(!(bits&(1u<<c))){c++;continue;}
            int start=c;while(c<22&&(bits&(1u<<c)))c++;
            lcd_fill_rect(x+start*scale,y+r*scale,(c-start)*scale,scale,colors[layer]);
        }
    }
}
static void title(const char *s) {
    lcd_clear(C_BG);lcd_fill_rect(0,0,W,42,C_PANEL);lcd_fill_rect(0,40,W,2,C_GOLD);center(10,s,C_TEXT,2);
}
void chess_draw_icon(int cx,int cy) {
    for(int r=0;r<4;r++)for(int c=0;c<4;c++)
        lcd_fill_rect(cx-24+c*12,cy-24+r*12,12,12,(r+c)&1?C_DARK:C_LIGHT);
    outline(cx-25,cy-25,50,50,C_GOLD);
    sprite(cx-22,cy-22,KING,2);
}
static void menu_art(void) {
    for(int r=0;r<4;r++)for(int c=0;c<4;c++)lcd_fill_rect(217+c*20,74+r*20,20,20,(r+c)&1?C_DARK:C_LIGHT);
    outline(216,73,82,82,C_GOLD);sprite(235,91,KING,2);
}
static void menu_draw(void) {
    title("CHESS");panel(14,55,191,112);panel(14,178,191,30);
    lcd_draw_text(24,68,"BT1  Play 1v1",C_TEXT,1);lcd_draw_text(24,96,"BT2  Play CPU",C_TEXT,1);lcd_draw_text(24,124,"BT4  Controls",C_TEXT,1);
    lcd_draw_text(24,148,chess_get_3d_enabled()?"JOY  3D: ON":"JOY  3D: OFF",C_GOLD,1);
    lcd_draw_text(24,185,"BT3  Back",C_TEXT,1);menu_art();if(g.notice)center(218,g.notice,C_GOLD,1);
}
static void bot_menu_draw(void) {
    title("PLAY CPU");panel(14,55,191,112);panel(14,178,191,30);
    lcd_draw_text(24,68,"BT1  Easy",C_TEXT,1);lcd_draw_text(24,96,"BT2  Medium",C_TEXT,1);
    lcd_draw_text(24,124,"BT4  Hard",C_TEXT,1);lcd_draw_text(24,185,"BT3  Back",C_TEXT,1);menu_art();
}
static void time_label(char *b,size_t size) {
    if(g.time_index)snprintf(b,size,"%u min + %u sec",(unsigned)time_choices[g.time_index],(unsigned)increment_choices[g.increment_index]);
    else snprintf(b,size,"Unlimited");
}
static void cycle_time(void) {
    g.time_index=(g.time_index+1)%sizeof time_choices;
    if(!g.time_index)g.increment_index=0;
    g.dirty=true;
}
static void cycle_increment(void) {
    if(g.time_index)g.increment_index=(g.increment_index+1)%sizeof increment_choices;
    g.dirty=true;
}
static void setup_draw(void) {
    title("CPU MATCH SETUP");panel(22,62,276,114);
    const char *levels[]={"","Easy","Medium","Hard"};char b[40];snprintf(b,sizeof b,"Difficulty: %s",levels[g.setup_level]);center(77,b,C_TEXT,1);
    time_label(b,sizeof b);center(104,b,C_GOLD,2);
    center(140,"BT1 Clock    BT2 Increment",C_TEXT,1);
    center(191,"BT4 Start    BT3 Back",C_MUTED,1);
}
static void multiplayer_menu_draw(void) {
    title("PLAY 1V1");panel(14,55,191,112);panel(14,178,191,30);
    lcd_draw_text(24,68,"BT1  Host",C_TEXT,1);lcd_draw_text(24,96,"BT2  Join",C_TEXT,1);
    lcd_draw_text(24,185,"BT3  Back",C_TEXT,1);menu_art();
}
static void search_draw(uint32_t now) {
    title(g.role==ROLE_HOST?"HOST CHESS":"JOIN CHESS");panel(24,60,272,114);
    center(76,g.role==ROLE_HOST?"Waiting for a client":"Searching for a host",C_TEXT,1);
    const char *dots[]={".",". .",". . ."};center(105,dots[(now/350)%3],C_GOLD,2);
    center(149,"Connect the UART link",C_MUTED,1);center(202,"BT3  Cancel",C_TEXT,1);
}
static void lobby_draw(void) {
    title("CHESS LOBBY");center(50,"White vs Black",C_MUTED,1);panel(14,71,140,96);panel(166,71,140,96);
    sprite(72,78,piece(me(),KING),1);sprite(224,78,piece(1-me(),KING),1);
    lcd_draw_text(30,108,me()==WHITE?"YOU White":"YOU Black",C_TEXT,1);
    lcd_draw_text(179,108,me()==WHITE?"OPP Black":"OPP White",C_TEXT,1);
    lcd_draw_text(30,140,g.ready?"READY":"NOT READY",g.ready?C_GOLD:C_MUTED,1);
    lcd_draw_text(179,140,g.other_ready?"READY":"NOT READY",g.other_ready?C_GOLD:C_MUTED,1);
    char time[40];time_label(time,sizeof time);
    center(174,time,C_GOLD,1);
    center(190,g.ready?"BT4 Unready":"BT4 Ready",C_TEXT,1);
    center(207,g.role==ROLE_HOST&&!g.ready?"BT1 Clock    BT2 Increment":g.role==ROLE_JOIN?"Host sets time control":"Unready to edit settings",C_MUTED,1);
    center(222,"BT3 Leave room",C_MUTED,1);
}
static void controls_draw(void) {
    title("CONTROLS");center(53,"Joystick: move cursor",C_TEXT,1);center(77,"BT4: select or move",C_TEXT,1);
    center(101,"BT2: cancel selection",C_TEXT,1);center(125,"BT3: match options",C_TEXT,1);
    center(149,"BT4: confirm promotion",C_TEXT,1);center(174,"Joy push: claim draw",C_GOLD,1);center(190,"Slide 1: pull & snap to slam",C_TEXT,1);center(211,"BT3  Back",C_MUTED,1);
}
static void algebraic(char *s,int sq) {s[0]=(char)('a'+sq%8);s[1]=(char)('8'-sq/8);s[2]=0;}
/* Project the 8x8 board into a shallow trapezoid, with integer math.
 * x/y are board grid coordinates in 1/256-square units. */
static int board_shake_x,board_shake_y;
static int board_x(int x,int y) {
    int width=chess_3d_enabled?192+g.tilt*(y-1024)/1024:208;
    return 118+board_shake_x+(x-1024)*width/2048;
}
static int board_y(int y) {return (chess_3d_enabled?22:7)+board_shake_y+y*(chess_3d_enabled?184:208)/2048;}
static void projected_sprite(int cx,int cy,int pc,int size) {
    if(!pc)return;
    uint16_t colors[]={color(pc)==WHITE?C_INK:C_IVORY,color(pc)==WHITE?C_IVORY:C_INK,color(pc)==WHITE?RGB565(194,177,145):RGB565(100,119,129)};
    for(int layer=0;layer<3;layer++)for(int y=0;y<size;y++) {
        uint32_t bits=sprites[type(pc)-1][layer][y*22/size];
        for(int x=0;x<size;) {
            if(!(bits&(1u<<(x*22/size)))) {x++;continue;}
            int first=x++;while(x<size&&(bits&(1u<<(x*22/size))))x++;
            lcd_fill_rect(cx-size/2+first,cy-size/2+y,x-first,1,colors[layer]);
        }
    }
}
static void projected_outline(int c,int r,int inset,uint16_t color) {
    int l=c*256+inset,t=r*256+inset,rr=(c+1)*256-inset,bb=(r+1)*256-inset;
    lcd_line(board_x(l,t),board_y(t),board_x(rr,t),board_y(t),color);
    lcd_line(board_x(l,bb),board_y(bb),board_x(rr,bb),board_y(bb),color);
    lcd_line(board_x(l,t),board_y(t),board_x(l,bb),board_y(bb),color);
    lcd_line(board_x(rr,t),board_y(t),board_x(rr,bb),board_y(bb),color);
}
static void draw_board(void) {
    int checked_king=in_check(&g.p,g.p.turn)?king_square(&g.p,g.p.turn):-1;
    uint32_t age=g.now-g.slam_at;
    unsigned land=slam_land_ms(),total=slam_total_ms();
    bool airborne=g.slam_active&&age<land;
    int impact=0;
    board_shake_x=board_shake_y=0;
    if(g.slam_active&&g.last_slam&&age>=land&&age<total) {
        unsigned t=age-land;
        /* Decaying alternating screen-space impulse. Full pull: 8px/5px. */
        impact=(int)(8u*g.last_slam*(total-age)/(255u*(total-land)));
        board_shake_x=(t/33u&1u)?impact:-impact;
        board_shake_y=(t/25u&1u)?impact*5/8:-impact*5/8;
    }
    /* Draw a small extruded edge under the board. */
    for(int d=1;chess_3d_enabled&&d<=5;d++)lcd_line(board_x(0,2048),board_y(2048)+d,board_x(2048,2048),board_y(2048)+d,RGB565(83,60,40));
    for(int r=0;r<8;r++) {
        int y0=board_y(r*256),y1=board_y((r+1)*256);
        uint16_t bg[8];
        for(int c=0;c<8;c++) {
            int s=to_view(r*8+c);bool dark=((s/8+s%8)&1)!=0;
            bg[c]=dark?C_DARK:C_LIGHT;
            if(s==g.p.last_from||s==g.p.last_to)bg[c]=dark?C_LAST_DARK:C_LAST_LIGHT;
            if(s==g.selected)bg[c]=C_SELECTED;
            if(s==checked_king)bg[c]=C_CHECK;
        }
        for(int y=y0;y<y1;y++) {
            int yy=r*256+(y-y0)*256/(y1-y0);
            int left=board_x(0,yy);
            for(int c=0;c<8;c++) {int right=board_x((c+1)*256,yy);lcd_fill_rect(left,y,right-left,1,bg[c]);left=right;}
        }
    }
    lcd_line(board_x(0,0),board_y(0),board_x(2048,0),board_y(0),C_GOLD);
    lcd_line(board_x(0,2048),board_y(2048),board_x(2048,2048),board_y(2048),C_GOLD);
    lcd_line(board_x(0,0),board_y(0),board_x(0,2048),board_y(2048),C_GOLD);
    lcd_line(board_x(2048,0),board_y(0),board_x(2048,2048),board_y(2048),C_GOLD);
    for(int v=0;v<64;v++) {
        int s=to_view(v),r=v/8,c=v%8,yy=r*256+128;
        int x=board_x(c*256+128,yy),y=board_y(yy);
        if(g.targets&(UINT64_C(1)<<s)) {
            if(g.p.b[s])projected_outline(c,r,25,C_SELECTED);
            else {lcd_fill_rect(x-3,y-2,6,4,C_SELECTED);lcd_fill_rect(x-2,y-3,4,6,C_SELECTED);}
        }
        if(g.p.b[s]&&!(airborne&&s==g.p.last_to)) {
            int size=chess_3d_enabled?21+g.tilt*(yy-1024)/8192:23;
            int px=x,py=y-1;
            /* Each piece rattles independently at high impact, not just the board. */
            if(impact&&g.last_slam>=160u) {
                unsigned phase=(age-land)/25u+(unsigned)s*3u;
                int jiggle=impact*3/8;
                px+=(phase&1u)?jiggle:-jiggle;
                py-=(phase%3u)*jiggle/2;
            }
            if(g.gesture_armed&&s==g.gesture_move.from)py-=2+g.gesture_peak*7/255;
            if(chess_3d_enabled||g.gesture_armed||impact)lcd_fill_rect(x-size/3,y+size/2-1,size*2/3,2,RGB565(104,83,65));
            projected_sprite(px,py,g.p.b[s],size);
        }
        if(!g.p.result&&s==g.cursor) {projected_outline(c,r,5,C_CURSOR);projected_outline(c,r,17,C_CURSOR);}
    }
    if(airborne&&g.p.last_from<64&&g.p.last_to<64) {
        int f=to_view(g.p.last_from),t=to_view(g.p.last_to);
        int q=(int)(age*256u/land);
        int gx=(f%8*256+128)*(256-q)/256+(t%8*256+128)*q/256;
        int gy=(f/8*256+128)*(256-q)/256+(t/8*256+128)*q/256;
        /* Normal moves hop; stronger slams climb higher and fall sharply. */
        unsigned peak=10u+46u*g.last_slam/255u;
        unsigned uq=(unsigned)q;
        unsigned up=166u; /* apex at 65%, then a fast downward strike */
        int lift;
        if(uq<up)lift=(int)(peak*uq*(2u*up-uq)/(up*up));
        else {unsigned d=uq-up,fall=256u-up;lift=(int)(peak*(fall*fall-d*d)/(fall*fall));}
        int x=board_x(gx,gy),y=board_y(gy);
        lcd_fill_rect(x-7,y+8,14,2,RGB565(104,83,65));
        int size=22+lift/9,cy=y-lift;
        if(cy<size/2+2)cy=size/2+2;
        projected_sprite(x,cy,g.p.b[g.p.last_to],size);
    }
    for(int i=0;i<8;i++) {
        char file[2]={(char)(me()==WHITE?'a'+i:'h'-i),0};char rank[2]={(char)(me()==WHITE?'8'-i:'1'+i),0};
        int yy=i*256+128;
        lcd_draw_text(board_x(i*256+128,2048)-3,223+board_shake_y/2,file,C_MUTED,1);
        lcd_draw_text(board_x(0,yy)-9,board_y(yy)-4,rank,C_MUTED,1);
    }
}
static void clock_text(int y,int side) {
    char b[16];unsigned secs=(g.clocks[side]+999)/1000;
    if(g.time_index)snprintf(b,sizeof b,"%c %02u:%02u",side==WHITE?'W':'B',secs/60,secs%60);else snprintf(b,sizeof b,"%c --:--",side==WHITE?'W':'B');
    lcd_draw_text(SX+4,y,b,g.p.turn==side?C_GOLD:C_TEXT,1);
}
static void options_draw(void) {
    panel(37,39,246,163);
    if(g.options==2) {center(55,"RESIGN MATCH?",C_GOLD,2);center(94,"Your opponent will win.",C_TEXT,1);center(132,"BT4 Confirm resignation",C_TEXT,1);center(158,"BT3 Go back",C_MUTED,1);return;}
    if(g.options==3){
        bool incoming=g.offer&&g.offer!=me()+1;
        bool claim=g.p.claim&&g.p.turn==me();
        center(50,"DRAW OPTIONS",C_GOLD,2);
        center(79,incoming?"BT1 Accept draw":g.offer?"Draw offer pending":"BT1 Offer draw",C_TEXT,1);
        center(98,incoming?"BT2 Decline draw":claim?"BT2 Claim draw":"BT2 Go back",C_TEXT,1);
        if(incoming&&claim)center(117,"BT4 Claim draw",C_TEXT,1);
        center(140,chess_get_3d_enabled()?"Joy push: 3D ON":"Joy push: 3D OFF",C_GOLD,1);
        center(173,"BT3 Go back",C_MUTED,1);return;
    }
    center(50,"MATCH OPTIONS",C_GOLD,2);
    center(79,(g.offer&&g.offer!=me()+1)||(g.p.claim&&g.p.turn==me())?"BT1 Draw options":g.offer==me()+1?"Draw offer pending":"BT1 Offer draw",C_TEXT,1);
    center(98,"BT2 Resign",C_TEXT,1);center(117,g.time_index?"BT4 Give opponent +15s":"BT4 Give time (untimed)",g.time_index?C_TEXT:C_MUTED,1);
    center(140,chess_get_3d_enabled()?"Joy push: 3D ON":"Joy push: 3D OFF",C_GOLD,1);
    center(157,"Clock keeps running",C_MUTED,1);
    center(180,"BT3 Resume",C_GOLD,1);
}
static void game_draw(void) {
    lcd_clear(C_BG);draw_board();panel(SX,7,87,208);
    lcd_draw_text(SX+4,14,"CHESS",C_GOLD,1);
    lcd_draw_text(SX+4,35,me()==WHITE?"WHITE":"BLACK",C_TEXT,1);
    lcd_fill_rect(SX+4,54,79,1,C_LINE);
    clock_text(59,WHITE);clock_text(72,BLACK);
    lcd_draw_text(SX+4,88,g.p.result?"MATCH OVER":g.countdown_ms?"GET READY":g.p.turn==me()?"YOUR TURN":g.bot?"CPU THINKING":"OPP TURN",C_TEXT,1);
    if(in_check(&g.p,g.p.turn))lcd_draw_text(SX+4,99,"CHECK!",C_GOLD,1);
    char b[16],a[3],z[3];
    snprintf(b,sizeof b,"M%u",(unsigned)g.p.ply/2+1);lcd_draw_text(SX+4,112,b,C_MUTED,1);
    if(g.p.last_from<64&&g.p.last_to<64) {algebraic(a,g.p.last_from);algebraic(z,g.p.last_to);snprintf(b,sizeof b,"%s-%s",a,z);lcd_draw_text(SX+4,128,b,C_MUTED,1);}
    if(g.p.result) {
        lcd_draw_text(SX+4,148,"BT4 Result",C_GOLD,1);
        lcd_draw_text(SX+4,176,"BT3 Result",C_MUTED,1);
    } else if(g.promotion_to>=0) {
        lcd_fill_rect(SX+2,54,83,158,C_PANEL);lcd_draw_text(SX+4,61,"PROMOTE",C_GOLD,1);
        sprite(SX+31,83,piece(me(),promos[g.promotion_index]),1);
        const char *names[]={"Queen","Rook","Bishop","Knight"};lcd_draw_text(SX+4,113,names[g.promotion_index],C_TEXT,1);
        lcd_draw_text(SX+4,142,"Joy < >",C_MUTED,1);lcd_draw_text(SX+4,164,"BT4 OK",C_TEXT,1);lcd_draw_text(SX+4,185,"BT2 Back",C_MUTED,1);
    } else {
        lcd_draw_text(SX+4,148,g.offer?(g.offer==me()+1?"Draw sent":"Draw offer"):g.game_notice?g.game_notice:(g.selected>=0?"BT4 Move":"BT4 Pick"),C_GOLD,1);
        lcd_draw_text(SX+4,162,"BT2 Back",C_MUTED,1);lcd_draw_text(SX+4,176,"BT3 Options",C_MUTED,1);if(g.p.claim&&g.p.turn==me())lcd_draw_text(SX+4,192,"Joy: Draw",C_GOLD,1);
    }
    if(!g.p.result) {
        lcd_draw_text(SX+4,219,g.gesture_armed?"RELEASE!":"SLAM",C_MUTED,1);
        lcd_fill_rect(SX+4,230,78,6,C_LINE);
        if(g.meter)lcd_fill_rect(SX+4,230,(int)g.meter*78/15,6,C_GOLD);
    }
    if(g.options)options_draw();
    if(g.countdown_ms&&!g.p.result) {
        char n[8];snprintf(n,sizeof n,"%u",(unsigned)(g.countdown_ms+999u)/1000u);
        panel(108,72,104,88);center(82,"GET READY",C_TEXT,1);center(105,n,C_GOLD,4);
    }
}
static const char *result_text(uint8_t result) {
    if(g.end_reason==END_RESIGN)return "Resignation";
    if(g.end_reason==END_FLAG)return result==FLAG_DRAW?"Time - no mating material":"Time expired";
    switch(result) {case AGREED:return "Draw agreed";case WHITE_WIN:case BLACK_WIN:return "Checkmate";case STALEMATE:return "Stalemate";case MATERIAL:return "Insufficient material";case FIVEFOLD:return "Fivefold repetition";case SEVENTYFIVE:return "75-move rule";case THREEFOLD:return "Threefold repetition";case FIFTY:return "50-move rule";default:return "";}
}
static void gameover_draw(void) {
    game_draw();
    if(!g.result_overlay||g.slam_active)return;
    bool draw=g.p.result>=STALEMATE;bool win=(g.p.result==WHITE_WIN&&me()==WHITE)||(g.p.result==BLACK_WIN&&me()==BLACK);
    panel(37,35,246,170);
    center(48,draw?"DRAW":win?"YOU WIN!":"YOU LOSE",C_GOLD,2);
    center(76,result_text(g.p.result),C_TEXT,1);
    char b[24],a[3],z[3];
    if(g.p.last_from<64&&g.p.last_to<64) {
        algebraic(a,g.p.last_from);algebraic(z,g.p.last_to);
        snprintf(b,sizeof b,"Last move: %s-%s",a,z);center(99,b,C_MUTED,1);
    }
    center(125,g.peer_gone?"Opponent left":g.retry?"Waiting for opponent":g.other_retry?"BT1 Accept rematch":"BT1 Rematch",C_TEXT,1);
    center(150,"BT4 View final board",C_GOLD,1);
    center(177,"BT3 Back to menu",C_MUTED,1);
}
static void countdown_feedback(void) {
    if(g.screen!=CHESS_GAME)return;
    int n=(g.countdown_ms+999u)/1000u;
    if(n==g.countdown_cue)return;
    if(n>0) {audio_countdown_beep(false);vibration_play(VIB_ASTEROID,100,CHESS_COUNTDOWN_VIB_MS);}
    else if(g.countdown_cue>0) {audio_countdown_beep(true);vibration_play(VIB_ASTEROID,100,CHESS_START_VIB_MS);}
    g.countdown_cue=(int8_t)n;g.dirty=true;
}
static void render(uint32_t now) {
    switch(g.screen) {
        case CHESS_SETUP:setup_draw();break;case CHESS_BOT_MENU:bot_menu_draw();break;case CHESS_MENU:menu_draw();break;case CHESS_MULTIPLAYER_MENU:multiplayer_menu_draw();break;
        case CHESS_HOST:case CHESS_JOIN:search_draw(now);break;case CHESS_LOBBY:lobby_draw();break;
        case CHESS_GAME:game_draw();break;case CHESS_GAMEOVER:gameover_draw();break;case CHESS_CONTROLS:controls_draw();break;
    }
    lcd_update();g.last_frame=now;g.dirty=false;
}

/* ==================== Game selector interface ==================== */
void chess_init(uint32_t now_ms) {
    ai_cancel_job();memset(&g,0,sizeof g);g.screen=CHESS_MENU;g.time_index=4;g.clock_at=now_ms;g.buttons=buttons();g.selected=g.promotion_to=-1;g.dirty=true;
    vibration_init();vibration_stop();audio_set_charge(false,0);audio_music_stop();render(now_ms);
}
ChessScreen chess_screen(void) {return g.screen;}
bool chess_update(uint32_t now_ms) {
    g.now=now_ms;
    unsigned b=buttons(),pressed=b&~g.buttons;g.buttons=b;
    clock_update(now_ms);
    if(!g.bot&&!g.peer_gone){tx_pump();rx_pump(now_ms);}
    switch(g.screen) {
    case CHESS_MENU:
        if(pressed&BT3) {if(!g.closing_role){vibration_stop();return true;}g.exit_after_close=true;g.notice="Closing room...";g.dirty=true;}
        else if(!g.closing_role) {
            if(pressed&BT1){g.notice=NULL;screen_set(CHESS_MULTIPLAYER_MENU);}
            else if(pressed&BT2){g.notice=NULL;screen_set(CHESS_BOT_MENU);}
            else if(pressed&BT4)screen_set(CHESS_CONTROLS);
            else if(pressed&BT5){chess_set_3d_enabled(!chess_get_3d_enabled());g.dirty=true;}
        }break;
    case CHESS_BOT_MENU:
        if(pressed&BT3)screen_set(CHESS_MENU);
        else if(pressed&(BT1|BT2|BT4)){g.setup_level=(pressed&BT1)?1:(pressed&BT2)?2:3;screen_set(CHESS_SETUP);}
        break;
    case CHESS_SETUP:
        if(pressed&BT3)screen_set(CHESS_BOT_MENU);
        else if(pressed&BT1)cycle_time();
        else if(pressed&BT2)cycle_increment();
        else if(pressed&BT4)bot_start(g.setup_level,now_ms);
        break;
    case CHESS_MULTIPLAYER_MENU:
        if(pressed&BT3)screen_set(CHESS_MENU);else if(pressed&BT1)search_start(ROLE_HOST,now_ms);else if(pressed&BT2)search_start(ROLE_JOIN,now_ms);break;
    case CHESS_HOST:case CHESS_JOIN:
        if(pressed&BT3)return_menu(now_ms,NULL,true);
        else if(g.peer&&now_ms-g.last_rx>TIMEOUT_MS){g.peer=0;g.id=make_id(now_ms);}
        break;
    case CHESS_LOBBY:
        if(pressed&BT3)return_menu(now_ms,NULL,true);
        else if((pressed&(BT1|BT2))&&g.role==ROLE_HOST&&!g.ready) {
            if(pressed&BT1)cycle_time();else cycle_increment();
            g.other_ready=false;g.last_tx=now_ms-NET_MS;
        }
        else if(pressed&BT4){g.ready=!g.ready;g.dirty=true;g.last_tx=now_ms-NET_MS;audio_foosball_cue(AUDIO_FB_READY);}
        break;
    case CHESS_GAME:
        if(g.countdown_ms){gesture_cancel();break;}
        if(g.options){gesture_cancel();options_input(pressed,now_ms);}else if(pressed&BT3){gesture_cancel();g.options=1;g.joy_x=g.joy_y=0;g.joy_next=0;g.dirty=true;}else game_input(pressed,now_ms);break;
    case CHESS_GAMEOVER:
        if(pressed&BT4){g.result_overlay=!g.result_overlay;g.dirty=true;}
        else if(pressed&BT3){if(g.result_overlay)return_menu(now_ms,NULL,!g.peer_gone);else {g.result_overlay=true;g.dirty=true;}}
        else if(g.result_overlay&&(pressed&BT1)&&g.bot)start_match(now_ms);
        else if(g.result_overlay&&(pressed&BT1)&&!g.retry&&!g.peer_gone){g.retry=true;g.dirty=true;g.last_tx=now_ms-NET_MS;audio_foosball_cue(AUDIO_FB_READY);}
        break;
    case CHESS_CONTROLS:if(pressed&BT3)screen_set(CHESS_MENU);break;
    }
    if(!g.bot&&!g.peer_gone&&g.role&&g.screen!=CHESS_HOST&&g.screen!=CHESS_JOIN&&now_ms-g.last_rx>TIMEOUT_MS) {
        if(g.screen==CHESS_GAMEOVER){g.peer_gone=true;g.retry=g.other_retry=false;g.dirty=true;}
        else return_menu(now_ms,"Connection lost",false);
    }
    if(!g.bot&&!g.peer_gone&&g.role==ROLE_HOST&&((g.screen==CHESS_LOBBY&&g.ready&&g.other_ready)||(g.screen==CHESS_GAMEOVER&&g.retry&&g.other_retry))) {
        start_match(now_ms);g.last_tx=now_ms-NET_MS;
    }
    if(g.closing_role) {
        if((int32_t)(now_ms-g.closing_until)>=0){g.closing_role=ROLE_NONE;if(g.exit_after_close){vibration_stop();return true;}}
        else if(now_ms-g.last_tx>=NET_MS)send_packet(now_ms,true);
    } else if(g.role&&!g.bot&&!g.peer_gone) {
        uint32_t interval=g.screen==CHESS_HOST||g.screen==CHESS_JOIN?HELLO_MS:NET_MS;
        if(now_ms-g.last_tx>=interval)send_packet(now_ms,false);
    }
    countdown_feedback();
    bot_update(now_ms);
    slam_tick();
    bool searching=g.screen==CHESS_HOST||g.screen==CHESS_JOIN;
    if(g.dirty||(searching&&now_ms-g.last_frame>=250u))render(now_ms);
    return false;
}