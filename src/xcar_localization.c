/**
 * @file xcar_localization.c
 * @brief 读取参考轨迹，在本机打开网页并按 mono_ms 原速绘制
 *
 * reference_trajectory 可以是采集目录，此时读取目录里的 wall_odom.csv。
 */
#define _POSIX_C_SOURCE 200809L

#include "wall_fusion_config.h"
#include "wall_replay.h"

#include <arpa/inet.h>
#include <errno.h>
#include <netinet/in.h>
#include <signal.h>
#include <spawn.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

extern char **environ;

static volatile sig_atomic_t gStop;

static void on_stop(int signo)
{
    (void)signo;
    gStop = 1;
}

static int write_all(int fd, const char *buf, size_t len)
{
    size_t off = 0;

    while (off < len)
    {
        ssize_t n = write(fd, buf + off, len - off);
        if (n < 0)
        {
            if (errno == EINTR)
            {
                continue;
            }
            return -1;
        }
        if (n == 0)
        {
            return -1;
        }
        off += (size_t)n;
    }
    return 0;
}


static int append_text(char **buf, size_t *len, size_t *cap, const char *text)
{
    size_t add = strlen(text);
    char *grown;

    if (*len + add + 1 > *cap)
    {
        size_t next = (*cap == 0) ? 4096 : *cap;
        while (*len + add + 1 > next)
        {
            next *= 2;
        }
        grown = realloc(*buf, next);
        if (grown == NULL)
        {
            return -1;
        }
        *buf = grown;
        *cap = next;
    }
    memcpy(*buf + *len, text, add + 1);
    *len += add;
    return 0;
}

static int append_escaped(char **buf, size_t *len, size_t *cap, const char *text)
{
    char tmp[16];

    for (; *text != '\0'; text++)
    {
        const char *piece = tmp;
        if (*text == '&')
        {
            piece = "&amp;";
        }
        else if (*text == '<')
        {
            piece = "&lt;";
        }
        else if (*text == '>')
        {
            piece = "&gt;";
        }
        else if (*text == '"')
        {
            piece = "&quot;";
        }
        else
        {
            tmp[0] = *text;
            tmp[1] = '\0';
        }
        if (append_text(buf, len, cap, piece) != 0)
        {
            return -1;
        }
    }
    return 0;
}

static const char *PAGE_HEAD =
    "<!DOCTYPE html><html lang=\"zh\"><head><meta charset=\"utf-8\">"
    "<title>墙面参考轨迹</title><style>"
    "html,body{margin:0;height:100%;background:#f4f1ea;color:#1c1915;"
    "font:14px/1.4 sans-serif;}"
    "header{padding:12px 16px 0;}h1{font-size:20px;margin:0 0 4px;font-weight:590;}"
    "p{margin:0;color:#5c564c;}#view{display:block;width:100%;height:calc(100% - 96px);"
    "cursor:grab;}#view.panning{cursor:grabbing;}"
    "</style></head><body><header><h1>墙面参考轨迹</h1>"
    "<p id=\"meta\"></p><p id=\"status\">准备</p></header>"
    "<canvas id=\"view\"></canvas><script>const SOURCE=\"";

static const char *PAGE_MID = "\";const S=[";

static const char *PAGE_FUS = "];const F=[";

static const char *PAGE_TAIL =
    "];"
    "const endOf=A=>A.length?A[A.length-1][0]:0;"
    "const DURATION=Math.max(endOf(S),endOf(F));"
    "const canvas=document.getElementById('view');"
    "const status=document.getElementById('status');"
    "const meta=document.getElementById('meta');"
    "meta.textContent=!S.length?'仅 IMU 判静 · 缺少轮速，未进行墙面定位 · '+SOURCE:'来源 '+SOURCE+' · 水平 wall_x（m，固件向右） · 垂直 wall_y（m，固件向上） · 蓝采集 · 红线是车体中心的 10 维 ESKF · 滚轮缩放 · 左键平移 · 等比例';"
    "const ctx=canvas.getContext('2d');"
    "const t0=performance.now();"
    "function clock(ms){const c=Math.max(0,Math.min(DURATION,ms));"
    "const total=Math.floor(c/1000);const m=Math.floor(total/60);const s=total%60;"
    "const tenth=Math.floor((c%1000)/100);"
    "return String(m).padStart(2,'0')+':'+String(s).padStart(2,'0')+'.'+tenth;}"
    "function indexAt(A,elapsed){if(!A.length)return 0;let lo=0,hi=A.length-1;while(lo<hi){"
    "const mid=(lo+hi+1)>>1;if(A[mid][0]<=elapsed)lo=mid;else hi=mid-1;}return lo;}"
    "function poseAt(A,elapsed){if(!A.length)return {x:0,y:0,i:0};const i=indexAt(A,elapsed);const a=A[i];"
    "const b=A[Math.min(i+1,A.length-1)];"
    "if(b[0]===a[0]||elapsed<=a[0])return {x:a[1],y:a[2],i};"
    "const u=Math.min(1,(elapsed-a[0])/(b[0]-a[0]));"
    "return {x:a[1]+(b[1]-a[1])*u,y:a[2]+(b[2]-a[2])*u,i};}"
    "function bounds(){const all=S.concat(F);let xmin=all[0][1],xmax=xmin,ymin=all[0][2],ymax=ymin;"
    "for(const p of all){if(p[1]<xmin)xmin=p[1];if(p[1]>xmax)xmax=p[1];"
    "if(p[2]<ymin)ymin=p[2];if(p[2]>ymax)ymax=p[2];}"
    "return {xmin:xmin-0.4,xmax:xmax+0.4,ymin:ymin-0.4,ymax:ymax+0.4};}"
    "const B=bounds();"
    "function fit(){const dpr=window.devicePixelRatio||1;"
    "const w=canvas.clientWidth,h=canvas.clientHeight;"
    "const px=Math.round(w*dpr),py=Math.round(h*dpr);"
    "if(canvas.width!==px||canvas.height!==py){canvas.width=px;canvas.height=py;}"
    "ctx.setTransform(dpr,0,0,dpr,0,0);return {w,h};}"
    "function strokeTo(A,pose,color){if(!A.length)return;ctx.beginPath();ctx.strokeStyle=color;ctx.lineWidth=1.75;"
    "for(let i=0;i<=pose.i;i++){const px=X(A[i][1]),py=Y(A[i][2]);"
    "if(i===0)ctx.moveTo(px,py);else ctx.lineTo(px,py);}"
    "ctx.lineTo(X(pose.x),Y(pose.y));ctx.stroke();}"
    "let X,Y,zoom=1,panX=0,panY=0;"
    "function layout(w,h){const left=56,right=16,top=12,bottom=36;"
    "const plotW=Math.max(1,w-left-right),plotH=Math.max(1,h-top-bottom);"
    "const spanX=B.xmax-B.xmin,spanY=B.ymax-B.ymin;"
    "const base=Math.min(plotW/spanX,plotH/spanY);"
    "const scale=base*zoom;"
    "const usedW=spanX*scale,usedH=spanY*scale;"
    "const ox=left+(plotW-usedW)/2+panX,oy=top+(plotH-usedH)/2+panY;"
    "return {scale,usedW,usedH,ox,oy,base,spanX,spanY,left,top,plotW,plotH};}"
    "function zoomAt(mx,my,factor){const view=fit();const L0=layout(view.w,view.h);"
    "const worldX=B.xmin+(mx-L0.ox)/L0.scale;"
    "const worldY=B.ymax-(my-L0.oy)/L0.scale;"
    "zoom=Math.min(40,Math.max(0.25,zoom*factor));"
    "const scale2=L0.base*zoom;"
    "const ox0=L0.left+(L0.plotW-L0.spanX*scale2)/2;"
    "const oy0=L0.top+(L0.plotH-L0.spanY*scale2)/2;"
    "panX=mx-(worldX-B.xmin)*scale2-ox0;"
    "panY=my-(B.ymax-worldY)*scale2-oy0;}"
    "function draw(elapsed){const view=fit();const w=view.w,h=view.h;"
    "ctx.clearRect(0,0,w,h);const L=layout(w,h);"
    "const scale=L.scale,ox=L.ox,oy=L.oy,usedW=L.usedW,usedH=L.usedH;"
    "X=x=>ox+(x-B.xmin)*scale;Y=y=>oy+(B.ymax-y)*scale;"
    "ctx.strokeStyle='#d9d3c7';ctx.fillStyle='#6b645b';ctx.lineWidth=1;"
    "ctx.font='12px sans-serif';ctx.textAlign='center';ctx.textBaseline='top';"
    "const xVis0=B.xmin+(0-ox)/scale,xVis1=B.xmin+(w-ox)/scale;"
    "const yVis0=B.ymax-(h-oy)/scale,yVis1=B.ymax-(0-oy)/scale;"
    "const x0=Math.max(Math.ceil(B.xmin),Math.floor(Math.min(xVis0,xVis1)));"
    "const x1=Math.min(Math.floor(B.xmax),Math.ceil(Math.max(xVis0,xVis1)));"
    "const y0=Math.max(Math.ceil(B.ymin),Math.floor(Math.min(yVis0,yVis1)));"
    "const y1=Math.min(Math.floor(B.ymax),Math.ceil(Math.max(yVis0,yVis1)));"
    "for(let x=x0;x<=x1;x++){const px=X(x);"
    "ctx.beginPath();ctx.moveTo(px,oy);ctx.lineTo(px,oy+usedH);ctx.stroke();"
    "ctx.fillText(String(x),px,oy+usedH+6);}"
    "ctx.textAlign='right';ctx.textBaseline='middle';"
    "for(let y=y0;y<=y1;y++){const py=Y(y);"
    "ctx.beginPath();ctx.moveTo(ox,py);ctx.lineTo(ox+usedW,py);ctx.stroke();"
    "ctx.fillText(String(y),ox-8,py);}"
    "ctx.strokeStyle='#1c1915';ctx.strokeRect(ox,oy,usedW,usedH);"
    "const pose=poseAt(S,elapsed);const fused=poseAt(F,elapsed);"
    "strokeTo(S,pose,'#0b57d0');strokeTo(F,fused,'#c5221f');"
    "if(S.length){ctx.fillStyle='#0b57d0';ctx.fillRect(X(S[0][1])-3,Y(S[0][2])-3,6,6);}"
    "ctx.beginPath();ctx.fillStyle='#c5221f';"
    "ctx.arc(X(fused.x),Y(fused.y),4.5,0,Math.PI*2);ctx.fill();"
    "status.textContent='记录时间 '+clock(elapsed)+' / '+clock(DURATION)"
    "+'  ·  采集 y '+pose.x.toFixed(3)+' m  z '+pose.y.toFixed(3)+' m'"
    "+'  ·  车体中心 y '+fused.x.toFixed(3)+' m  z '+fused.y.toFixed(3)+' m  ·  1:1';}"
    "if(!S.length) status.textContent='IMU 静止 · '+clock(elapsed)+' / '+clock(DURATION);"
    "function frame(now){const elapsed=Math.min(DURATION,now-t0);draw(elapsed);"
    "if(elapsed<DURATION)requestAnimationFrame(frame);}"
    "requestAnimationFrame(frame);"
    "function elapsedNow(){return Math.min(DURATION,performance.now()-t0);}"
    "window.addEventListener('resize',()=>draw(elapsedNow()));"
    "canvas.addEventListener('wheel',ev=>{"
    "ev.preventDefault();"
    "const rect=canvas.getBoundingClientRect();"
    "let dy=ev.deltaY;"
    "if(ev.deltaMode===1)dy*=16;else if(ev.deltaMode===2)dy*=canvas.clientHeight;"
    "zoomAt(ev.clientX-rect.left,ev.clientY-rect.top,Math.exp(-dy*0.0015));"
    "draw(elapsedNow());"
    "},{passive:false});"
    "let dragging=false,lastX=0,lastY=0;"
    "canvas.addEventListener('mousedown',ev=>{"
    "if(ev.button!==0)return;"
    "dragging=true;lastX=ev.clientX;lastY=ev.clientY;"
    "canvas.classList.add('panning');"
    "});"
    "window.addEventListener('mousemove',ev=>{"
    "if(!dragging)return;"
    "panX+=ev.clientX-lastX;panY+=ev.clientY-lastY;"
    "lastX=ev.clientX;lastY=ev.clientY;"
    "draw(elapsedNow());"
    "});"
    "window.addEventListener('mouseup',ev=>{"
    "if(ev.button!==0)return;"
    "dragging=false;canvas.classList.remove('panning');"
    "});"
    "</script></body></html>";

static int append_series(char **buf, size_t *len, size_t *cap, const wallReplayPoint_t *pts, size_t count)
{
    char item[128];

    for (size_t i = 0; i < count; i++)
    {
        int wrote = snprintf(item, sizeof(item), "%s[%.0f,%.5f,%.5f]",
                             (i == 0) ? "" : ",", pts[i].t_ms, pts[i].x_m, pts[i].y_m);
        if (wrote < 0 || (size_t)wrote >= sizeof(item) || append_text(buf, len, cap, item) != 0)
        {
            return -1;
        }
    }
    return 0;
}

static int build_page(const wallReplayPoint_t *collected, size_t nCollected,
                      const wallReplayPoint_t *fusion, size_t nFusion,
                      const char *source, char **page, size_t *page_len)
{
    char *buf = NULL;
    size_t len = 0;
    size_t cap = 0;

    if (append_text(&buf, &len, &cap, PAGE_HEAD) != 0 ||
        append_escaped(&buf, &len, &cap, source) != 0 ||
        append_text(&buf, &len, &cap, PAGE_MID) != 0 ||
        append_series(&buf, &len, &cap, collected, nCollected) != 0 ||
        append_text(&buf, &len, &cap, PAGE_FUS) != 0 ||
        append_series(&buf, &len, &cap, fusion, nFusion) != 0 ||
        append_text(&buf, &len, &cap, PAGE_TAIL) != 0)
    {
        free(buf);
        return -1;
    }
    *page = buf;
    *page_len = len;
    return 0;
}

static void serve_client(int client, const char *page, size_t page_len)
{
    char req[2048];
    size_t got = 0;
    char header[256];
    int wrote;

    while (got + 1 < sizeof(req))
    {
        ssize_t n = read(client, req + got, sizeof(req) - 1 - got);
        if (n < 0)
        {
            if (errno == EINTR)
            {
                continue;
            }
            return;
        }
        if (n == 0)
        {
            break;
        }
        got += (size_t)n;
        req[got] = '\0';
        if (strstr(req, "\r\n\r\n") != NULL)
        {
            break;
        }
    }
    wrote = snprintf(header, sizeof(header),
                     "HTTP/1.1 200 OK\r\n"
                     "Content-Type: text/html; charset=utf-8\r\n"
                     "Content-Length: %zu\r\n"
                     "Connection: close\r\n"
                     "Cache-Control: no-store\r\n"
                     "\r\n",
                     page_len);
    if (wrote < 0 || (size_t)wrote >= sizeof(header))
    {
        return;
    }
    if (write_all(client, header, (size_t)wrote) != 0)
    {
        return;
    }
    (void)write_all(client, page, page_len);
}

static int open_browser(const char *url)
{
    pid_t pid;
    char *argv[] = {"xdg-open", (char *)url, NULL};
    struct sigaction sa;

    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = SIG_IGN;
    sigaction(SIGCHLD, &sa, NULL);
    if (posix_spawnp(&pid, "xdg-open", NULL, NULL, argv, environ) != 0)
    {
        return -1;
    }
    return 0;
}

static int serve(const char *page, size_t page_len, const char **url_out)
{
    int fd;
    struct sockaddr_in addr;
    socklen_t addr_len = sizeof(addr);
    int opt = 1;
    static char url[64];
    struct sigaction sa;

    fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0)
    {
        perror("socket");
        return -1;
    }
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(0);
    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) != 0 ||
        listen(fd, 8) != 0 ||
        getsockname(fd, (struct sockaddr *)&addr, &addr_len) != 0)
    {
        perror("listen");
        close(fd);
        return -1;
    }

    snprintf(url, sizeof(url), "http://127.0.0.1:%u/", (unsigned)ntohs(addr.sin_port));
    *url_out = url;
    printf("轨迹页：%s\n", url);
    fflush(stdout);
    if (open_browser(url) != 0)
    {
        fprintf(stderr, "没能自动打开浏览器，请手动打开上面的地址\n");
    }

    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_stop;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    printf("Ctrl+C 结束\n");
    fflush(stdout);

    while (!gStop)
    {
        int client = accept(fd, NULL, NULL);
        pid_t child;
        struct timeval tv;

        if (client < 0)
        {
            if (errno == EINTR)
            {
                continue;
            }
            perror("accept");
            break;
        }
        tv.tv_sec = 2;
        tv.tv_usec = 0;
        setsockopt(client, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        setsockopt(client, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
        child = fork();
        if (child == 0)
        {
            close(fd);
            serve_client(client, page, page_len);
            close(client);
            _exit(0);
        }
        close(client);
        if (child < 0)
        {
            perror("fork");
        }
    }
    close(fd);
    return 0;
}

int main(int argc, char **argv)
{
    const char *config_path = (argc >= 2) ? argv[1] : "config/wall_fusion.conf";
    wallFusionConfig_t cfg;
    wallReplayPoint_t *collected = NULL;
    wallReplayPoint_t *fusion = NULL;
    size_t n_collected = 0;
    size_t n_fusion = 0;
    char *page = NULL;
    size_t page_len = 0;
    const char *url = NULL;
    int rc;

    signal(SIGPIPE, SIG_IGN);
    signal(SIGCHLD, SIG_IGN);
    if (wallFusionConfigLoad(config_path, &cfg) != WALL_FUSION_OK)
    {
        fprintf(stderr, "读配置失败：%s\n请在仓库根目录运行，或传入配置路径\n", config_path);
        return 1;
    }
    if (wallReplayRun(cfg.referenceTrajectory, cfg.leverImuToBodyM, &collected, &n_collected, &fusion,
                      &n_fusion) != 0)
    {
        return 1;
    }
    if (n_collected) printf("采集 %zu 点，%.1f s\n", n_collected, collected[n_collected - 1].t_ms / 1000.0);
    if (build_page(collected, n_collected, fusion, n_fusion, cfg.referenceTrajectory, &page, &page_len) != 0)
    {
        fprintf(stderr, "生成网页失败\n");
        free(collected);
        free(fusion);
        return 1;
    }
    free(collected);
    free(fusion);
    rc = serve(page, page_len, &url);
    free(page);
    return (rc == 0) ? 0 : 1;
}
