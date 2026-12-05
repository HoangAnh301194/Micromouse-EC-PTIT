#include "maze_core.h"
#include <string.h>
#include <math.h>
#include <limits.h>
static const int8_t dx[4]= {
    0,1,0,-1
},dy[4]= {
    1,0,-1,0
};
static uint8_t valid(const MazeGrid *g,int x,int y) {
    return g&&g->size>=2&&g->size<=16&&x>=0&&y>=0&&x<g->size&&y<g->size;
}
static uint8_t bit(uint8_t d) {
    return (uint8_t)(1u<<d);
}
static uint8_t goalok(uint8_t n,uint8_t a,uint8_t b,uint8_t c,uint8_t d) {
    return n>=2&&n<=16&&a<=c&&b<=d&&c<n&&d<n&&(c||d);
}
uint8_t Maze_SetGoal(MazeGrid *g,uint8_t a,uint8_t b,uint8_t c,uint8_t d) {
    if(!g||!goalok(g->size,a,b,c,d))return 0;
    g->gx1=a;
    g->gy1=b;
    g->gx2=c;
    g->gy2=d;
    g->solved_flag=0;
    return 1;
}
uint8_t Maze_InGoal(const MazeGrid *g,uint8_t x,uint8_t y) {
    return valid(g,x,y)&&x>=g->gx1&&x<=g->gx2&&y>=g->gy1&&y<=g->gy2;
}
static void edge(MazeGrid *g,int x,int y,uint8_t d,uint8_t w) {
    uint8_t b=bit(d);
    g->known[y][x]|=b;
    if(w)g->walls[y][x]|=b;
    else g->walls[y][x]&=(uint8_t)~b;
}
uint8_t Maze_SetEdge(MazeGrid *g,uint8_t x,uint8_t y,uint8_t d,uint8_t w) {
    int nx,ny;
    if(!valid(g,x,y)||d>3||w>1)return 0;
    nx=x+dx[d];
    ny=y+dy[d];
    if(!valid(g,nx,ny)) {
        edge(g,x,y,d,1);
        return w;
    }
    if(!(g->known[y][x]&bit(d))||!!(g->walls[y][x]&bit(d))!=w)g->solved_flag=0;
    edge(g,x,y,d,w);
    edge(g,nx,ny,(uint8_t)((d+2u)&3u),w);
    return 1;
}
uint8_t Maze_Init(MazeGrid *g,uint8_t n,uint8_t a,uint8_t b,uint8_t c,uint8_t d,uint8_t e) {
    uint8_t i;
    if(!g||!goalok(n,a,b,c,d)||e>2)return 0;
    memset(g,0,sizeof(*g));
    g->size=n;
    g->end_mode=e;
    Maze_SetGoal(g,a,b,c,d);
    for(i=0;i<n;i++) {
        edge(g,i,n-1,0,1);
        edge(g,n-1,i,1,1);
        edge(g,i,0,2,1);
        edge(g,0,i,3,1);
    }
    return 1;
}
uint8_t Maze_CanMove(const MazeGrid *g,uint8_t x,uint8_t y,uint8_t d,MazeFloodMode m) {
    uint8_t b;
    if(!valid(g,x,y)||d>3||!valid(g,x+dx[d],y+dy[d])||(m!=MAZE_FLOOD_OPTIMISTIC&&m!=MAZE_FLOOD_VERIFIED))return 0;
    b=bit(d);
    return !(g->walls[y][x]&b)&&(m==MAZE_FLOOD_OPTIMISTIC||(g->known[y][x]&b));
}
uint8_t Maze_FloodFill(MazeGrid *g,MazeFloodMode m,uint8_t to_start) {
    uint16_t q[256],head=0,tail=0,count=0;
    uint8_t x,y,d;
    if(!g||!goalok(g->size,g->gx1,g->gy1,g->gx2,g->gy2)||m>MAZE_FLOOD_VERIFIED)return 0;
    for(y=0;y<16;y++)for(x=0;x<16;x++)g->flood[y][x]=MAZE_INF;
    for(y=0;y<g->size;y++)for(x=0;x<g->size;x++)if(to_start?(x==0&&y==0):Maze_InGoal(g,x,y)) {
        g->flood[y][x]=0;
        q[tail]=(uint16_t)(16*y+x);
        tail=(tail+1u)&255u;
        count++;
    }
    while(count) {
        uint16_t id=q[head];
        head=(head+1u)&255u;
        count--;
        x=(uint8_t)(id%16);
        y=(uint8_t)(id/16);
        for(d=0;d<4;d++)if(Maze_CanMove(g,x,y,d,m)) {
            uint8_t nx=(uint8_t)(x+dx[d]),ny=(uint8_t)(y+dy[d]);
            if(g->flood[ny][nx]==MAZE_INF) {
                g->flood[ny][nx]=(uint16_t)(g->flood[y][x]+1u);
                q[tail]=(uint16_t)(16*ny+nx);
                tail=(tail+1u)&255u;
                count++;
            }
        }
    }
    return 1;
}
uint8_t Maze_FloodFillFrontier(MazeGrid *g,MazeFloodMode m) {
    uint16_t q[256],head=0,tail=0,count=0;
    uint8_t x,y,d;
    if(!g||!goalok(g->size,g->gx1,g->gy1,g->gx2,g->gy2)||m>MAZE_FLOOD_VERIFIED)return 0;
    for(y=0;y<16;y++)for(x=0;x<16;x++)g->flood[y][x]=MAZE_INF;
    for(y=0;y<g->size;y++)for(x=0;x<g->size;x++) {
        /* Reciprocal edge observations may complete a cell without entering it.
         * visited is physical traversal history, not a map-information target. */
        if((g->known[y][x]&15u)!=15u) {
            uint8_t open_edge=0;
            for(d=0;d<4;d++)if(Maze_CanMove(g,x,y,d,m)) {
                open_edge=1;
                break;
            }
            if(open_edge) {
                g->flood[y][x]=0;
                q[tail]=(uint16_t)(16*y+x);
                tail=(tail+1u)&255u;
                count++;
            }
        }
    }
    while(count) {
        uint16_t id=q[head];
        head=(head+1u)&255u;
        count--;
        x=(uint8_t)(id%16);
        y=(uint8_t)(id/16);
        for(d=0;d<4;d++)if(Maze_CanMove(g,x,y,d,m)) {
            uint8_t nx=(uint8_t)(x+dx[d]),ny=(uint8_t)(y+dy[d]);
            if(g->flood[ny][nx]==MAZE_INF) {
                g->flood[ny][nx]=(uint16_t)(g->flood[y][x]+1u);
                q[tail]=(uint16_t)(16*ny+nx);
                tail=(tail+1u)&255u;
                count++;
            }
        }
    }
    return 1;
}
uint8_t Maze_NextExploreDir(const MazeGrid *g,uint8_t x,uint8_t y,uint8_t dir,uint8_t frontier) {
    uint8_t d,best=MAZE_NO_DIR,rankbest=255;
    uint16_t min=MAZE_INF;
    if(!valid(g,x,y)||dir>3||g->flood[y][x]==0)return best;
    /* Never traverse an unobserved edge; optimistic flood only ranks candidates. */for(d=0;d<4;d++)if(Maze_CanMove(g,x,y,d,MAZE_FLOOD_VERIFIED)) {
        uint8_t nx=(uint8_t)(x+dx[d]),ny=(uint8_t)(y+dy[d]),diff=(uint8_t)((d-dir)&3u);
        uint8_t rank=(uint8_t)((frontier&&((g->known[ny][nx]&15u)!=15u)?0:4)+(diff==0?0:diff==2?2:1));
        uint16_t f=g->flood[ny][nx];
        if(f!=MAZE_INF&&(f<min||(f==min&&rank<rankbest))) {
            min=f;
            rankbest=rank;
            best=d;
        }
    }
    return best;
}
uint8_t Maze_IsOptimalConverged(MazeGrid *g) {
    uint16_t optimistic,verified;
    if(!Maze_FloodFill(g,MAZE_FLOOD_OPTIMISTIC,0))return 0;
    optimistic=g->flood[0][0];
    if(!Maze_FloodFill(g,MAZE_FLOOD_VERIFIED,0))return 0;
    verified=g->flood[0][0];
    g->solved_flag=(uint8_t)(verified!=MAZE_INF&&verified==optimistic);
    return g->solved_flag;
}
uint32_t Maze_StraightTimeMs(uint8_t cells,const MazeTiming *t) {
    float s,v,a,ms;
    if(!t||!cells||cells>15||!isfinite(t->cruise_mm_s)||!isfinite(t->acc_mm_s2)||t->cruise_mm_s<=0||t->acc_mm_s2<=0)return UINT32_MAX;
    s=180.0f*cells;
    v=t->cruise_mm_s;
    a=t->acc_mm_s2;
    ms=1000.0f*(s<=v*v/a?2.0f*sqrtf(s/a):s/v+v/a);
    if(!isfinite(ms)||ms>=4294967040.0f)return UINT32_MAX;
    return (uint32_t)ceilf(ms);
}
static uint16_t sid(uint8_t x,uint8_t y,uint8_t d) {
    return (uint16_t)((16u*y+x)*4u+d);
}
static uint8_t front(const MazeGrid *g,uint8_t x,uint8_t y,uint8_t d) {
    return !!(g->known[y][x]&g->walls[y][x]&bit(d));
}
static uint32_t add(uint32_t a,uint32_t b) {
    return a>UINT32_MAX-b?UINT32_MAX:a+b;
}
static void relax(MazePlannerWorkspace *w,uint16_t u,uint16_t v,uint32_t cost,uint8_t len) {
    uint32_t n=add(w->dist[u],cost);
    if(n<w->dist[v]) {
        w->dist[v]=n;
        w->prev[v]=u;
        w->length[v]=len;
    }
}
static uint8_t emit(MazeSegment *o,size_t cap,size_t *n,uint8_t kind,uint8_t cells,uint8_t d,uint8_t wall) {
    if(*n>=cap)return 0;
    o[*n]=(MazeSegment) {
        kind,cells,d,wall
    };
    ++*n;
    return 1;
}
uint8_t Maze_PlanCorridorDijkstra(const MazeGrid *g,const MazeTiming *t,
MazePlannerWorkspace *w,MazeSegment *o,size_t cap,size_t *count,uint32_t *est)
{
    uint16_t i,u,end=UINT16_MAX,nrev=0;
    size_t n=0;
    uint32_t costs[16]= {
        0
    };
    if(!count||!est)return 0;
    *count=0;
    *est=0;
    if(!g||!goalok(g->size,g->gx1,g->gy1,g->gx2,g->gy2)||
    !t||!w||!o||!cap||!t->turn_90_ms||!t->turn_180_ms)return 0;
    for(i=1;i<g->size;i++) {
        costs[i]=Maze_StraightTimeMs((uint8_t)i,t);
        if(costs[i]==UINT32_MAX)return 0;
    }
    for(i=0;i<1024;i++) {
        w->dist[i]=UINT32_MAX;
        w->prev[i]=UINT16_MAX;
        w->used[i]=0;
        w->length[i]=0;
    }
    w->dist[0]=0;
    /* Each graph edge is optional pivot + one straight + optional front align.
     * Thus a settled state always represents a stop at a cell center and any
     * required front alignment has already been charged. No chained pivots. */
    for(;;) {
        uint8_t x,y,d,nd,k;
        uint32_t best=UINT32_MAX;
        u=UINT16_MAX;
        for(i=0;i<1024;i++)if(!w->used[i]&&w->dist[i]<best) {
            u=i;
            best=w->dist[i];
        }
        if(u==UINT16_MAX)break;
        w->used[u]=1;
        x=(uint8_t)((u/4)%16);
        y=(uint8_t)(u/64);
        d=(uint8_t)(u%4);
        if(Maze_InGoal(g,x,y)) {
            end=u;
            break;
        }
        for(nd=0;nd<4;nd++) {
            uint8_t nx=x,ny=y,diff=(uint8_t)((nd-d)&3u);
            uint32_t turn=diff==0?0:diff==2?t->turn_180_ms:t->turn_90_ms;
            if(u==0&&diff&&front(g,x,y,d))turn=add(turn,t->align_ms);
            for(k=1;k<g->size;k++) {
                uint32_t cost;
                if(!Maze_CanMove(g,nx,ny,nd,MAZE_FLOOD_VERIFIED))break;
                nx=(uint8_t)(nx+dx[nd]);
                ny=(uint8_t)(ny+dy[nd]);
                cost=add(turn,add(costs[k],front(g,nx,ny,nd)?t->align_ms:0));
                relax(w,u,sid(nx,ny,nd),cost,k);
            }
        }
    }
    if(end==UINT16_MAX)return 0;
    for(u=end;u!=0;u=w->prev[u]) {
        if(nrev>=1024||w->prev[u]==UINT16_MAX)return 0;
        w->reverse[nrev++]=u;
    }
    while(nrev) {
        uint8_t x,y,d,k,pd,fw;
        u=w->reverse[--nrev];
        x=(uint8_t)((u/4)%16);
        y=(uint8_t)(u/64);
        d=(uint8_t)(u%4);
        k=w->length[u];
        pd=(uint8_t)(w->prev[u]%4);
        fw=front(g,x,y,d);
        if(pd!=d) {
            if(w->prev[u]==0&&front(g,0,0,pd)&&
            !emit(o,cap,&n,MAZE_SEG_FRONT_ALIGN,0,pd,1))return 0;
            if(!emit(o,cap,&n,MAZE_SEG_PIVOT,0,d,0))return 0;
        }
        if(!emit(o,cap,&n,MAZE_SEG_STRAIGHT,k,d,fw))return 0;
        if(fw&&!emit(o,cap,&n,MAZE_SEG_FRONT_ALIGN,0,d,1))return 0;
    }
    *count=n;
    *est=w->dist[end];
    return 1;
}
size_t Maze_ExportMap1(const MazeGrid *g,uint8_t *o,size_t cap) {
    uint8_t x,y,n;
    if(!g||!o||!valid(g,0,0))return 0;
    n=g->size;
    if(cap<8u+(size_t)n*n)return 0;
    memcpy(o,"MAP1",4);
    o[4]=o[5]=n;
    o[6]=o[7]=0;
    for(y=0;y<n;y++)for(x=0;x<n;x++)o[8u+(size_t)y*n+x]=g->walls[y][x]&15u;
    return 8u+(size_t)n*n;
}
size_t Maze_SerializePersist(const MazeGrid *g,uint8_t *o,size_t cap) {
    uint8_t x,y,n;
    size_t nn;
    if(!g||!o||!goalok(g->size,g->gx1,g->gy1,g->gx2,g->gy2)||g->end_mode>2)return 0;
    n=g->size;
    nn=(size_t)n*n;
    if(cap<16u+2u*nn)return 0;
    memset(o,0,16);
    memcpy(o,"MZP1",4);
    o[4]=1;
    o[5]=n;
    o[6]=g->gx1;
    o[7]=g->gy1;
    o[8]=g->gx2;
    o[9]=g->gy2;
    o[10]=g->end_mode;
    o[11]=!!g->solved_flag;
    o[12]=(uint8_t)g->explore_runs;
    o[13]=(uint8_t)(g->explore_runs>>8);
    for(y=0;y<n;y++)for(x=0;x<n;x++) {
        size_t i=(size_t)y*n+x;
        o[16+i]=g->walls[y][x];
        o[16+nn+i]=g->known[y][x];
    }
    return 16u+2u*nn;
}
uint8_t Maze_DeserializePersist(MazeGrid *g,const uint8_t *in,size_t len) {
    MazeGrid tmp;
    uint8_t x,y,d,n,legacy;
    size_t nn;
    if(!g||!in||len<8)return 0;
    legacy=(uint8_t)(memcmp(in,"MAP1",4)==0);
    if(legacy) {
        n=in[4];
        if(n<2||n>16||in[5]!=n||in[6]||in[7]||len!=8u+(size_t)n*n)return 0;
        if(!Maze_Init(&tmp,n,(uint8_t)((n-1)/2),(uint8_t)((n-1)/2),(uint8_t)(n/2),(uint8_t)(n/2),1))return 0;
    }else {
        if(len<16||memcmp(in,"MZP1",4)||in[4]!=1||in[11]>1||in[14]||in[15])return 0;
        n=in[5];
        if(n<2||n>16||len!=16u+2u*(size_t)n*n||!Maze_Init(&tmp,n,in[6],in[7],in[8],in[9],in[10]))return 0;
        tmp.explore_runs=(uint16_t)(in[12]|((uint16_t)in[13]<<8));
    }
    nn=(size_t)n*n;
    for(y=0;y<n;y++)for(x=0;x<n;x++) {
        size_t i=(size_t)y*n+x;
        uint8_t walls=in[(legacy?8:16)+i],known=legacy?walls:in[16+nn+i];
        if(walls>15||known>15||(walls&~known))return 0;
        /* Legacy zero wall bits are UNKNOWN, never verified open. */tmp.walls[y][x]=walls;
        tmp.known[y][x]=known;
    }
    for(y=0;y<n;y++)for(x=0;x<n;x++)for(d=0;d<4;d++) {
        uint8_t b=bit(d),ob=bit((uint8_t)((d+2)&3));
        int nx=x+dx[d],ny=y+dy[d];
        if(!valid(&tmp,nx,ny)) {
            if(!(tmp.walls[y][x]&tmp.known[y][x]&b))return 0;
        }else if(!!(tmp.walls[y][x]&b)!=!!(tmp.walls[ny][nx]&ob)||!!(tmp.known[y][x]&b)!=!!(tmp.known[ny][nx]&ob))return 0;
    }
    if(!legacy&&in[11])Maze_IsOptimalConverged(&tmp);
    *g=tmp;
    return 1;
}


/* A* adapted from main: Maze_CalculateOptimalPath. The original state
 * (x,y,heading) and forward/quarter-turn costs are retained. Fold turns
 * into each forward edge; two 90 degree turns cost 440, cheaper than the
 * original direct U-turn (450). Manhattan*100 is a consistent lower bound.
 * No extra workspace or unverified edges. Called outside the control ISR. */
static uint32_t astar_h(const MazeGrid *g,uint8_t x,uint8_t y,uint8_t back){
    if(back)return 100u*((uint32_t)x+y);
    unsigned a=x<g->gx1?(unsigned)(g->gx1-x):x>g->gx2?(unsigned)(x-g->gx2):0u;
    unsigned b=y<g->gy1?(unsigned)(g->gy1-y):y>g->gy2?(unsigned)(y-g->gy2):0u;
    return 100u*(a+b);
}
uint8_t Maze_PlanAStar(const MazeGrid *g,uint8_t x,uint8_t y,uint8_t dir,uint8_t to_start,
                      MazePlannerWorkspace *ws,uint8_t *out,size_t cap,size_t *count,uint32_t *cost){
    if(!count)return 0;
    *count=0;
    if(cost)*cost=0;
    if(!g || !ws || !out || !valid(g,x,y) || dir>3u || g->size>16u)return 0;
    uint16_t start=(uint16_t)(((unsigned)y*16u+x)*4u+dir);
    uint16_t goal=UINT16_MAX;
    for(unsigned i=0;i<MAZE_MAX_STATES;i++){
        ws->dist[i]=UINT32_MAX;ws->prev[i]=UINT16_MAX;ws->used[i]=0;
    }
    ws->dist[start]=0;
    for(unsigned iter=0;iter<MAZE_MAX_STATES;iter++){
        uint16_t best=UINT16_MAX;
        uint32_t f=UINT32_MAX;
        for(uint16_t i=0;i<MAZE_MAX_STATES;i++){
            if(ws->used[i] || ws->dist[i]==UINT32_MAX)continue;
            uint32_t fi=ws->dist[i]+astar_h(g,(uint8_t)((i/4u)%16u),(uint8_t)(i/64u),to_start);
            if(fi<f){f=fi;best=i;}
        }
        if(best==UINT16_MAX)break;
        ws->used[best]=1;
        uint8_t bx=(uint8_t)((best/4u)%16u),by=(uint8_t)(best/64u),bd=(uint8_t)(best%4u);
        if(to_start?(!bx&&!by):Maze_InGoal(g,bx,by)){goal=best;break;}
        for(uint8_t nd=0;nd<4u;nd++){
            if(!Maze_CanMove(g,bx,by,nd,MAZE_FLOOD_VERIFIED))continue;
            unsigned nx=(unsigned)((int)bx+dx[nd]),ny=(unsigned)((int)by+dy[nd]);
            uint16_t next=(uint16_t)((ny*16u+nx)*4u+nd);
            unsigned turn=(nd+4u-bd)%4u;
            if(turn==3u)turn=1u;
            uint32_t ng=ws->dist[best]+100u+220u*turn;
            if(!ws->used[next] && ng<ws->dist[next]){
                ws->dist[next]=ng;ws->prev[next]=best;
            }
        }
    }
    if(goal==UINT16_MAX)return 0;
    size_t n=0;
    for(uint16_t s=goal;s!=start;s=ws->prev[s]){
        if(s>=MAZE_MAX_STATES || n>=cap || n>=MAZE_MAX_STATES || ws->prev[s]==UINT16_MAX)return 0;
        ws->reverse[n++]=s;
    }
    for(size_t i=0;i<n;i++)out[i]=(uint8_t)(ws->reverse[n-1u-i]%4u);
    *count=n;if(cost)*cost=ws->dist[goal];
    return 1;
}
