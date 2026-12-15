#include "sdkconfig.h"
#include "grid_task.h"
#include "cslam_config.h"
#include "cslam_task.h"
#include "wifi_task.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_random.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"
#include <string.h>
#include <stdlib.h>
#include <unistd.h>

#define IDS 31
typedef struct {
    slam_pose_t pose;
    scan_t scan;
    bool valid;
} entry_t;
static entry_t *layers[IDS];
static SemaphoreHandle_t lock;
static occupancy_t *work;
static uint8_t *front, *back;
static bool dirty, ready;
static uint32_t run, revision, generation;
typedef struct { bool valid; slam_pose_t pose; } snapshot_t;
static snapshot_t *snapshot;
static uint8_t group_id;
static TaskHandle_t worker;

static void *ram(size_t n) {
    return heap_caps_calloc(1,n,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
}

void grid_reset(void) {
    if (!worker) return;
    xSemaphoreTake(lock,portMAX_DELAY);
    for (int i=0;i<IDS;++i)
        if (layers[i]) memset(layers[i],0,sizeof(entry_t)*GRAPH_MAX_POSES);
    run=esp_random();
    ++generation;
    revision=0;
    ready=dirty=false;
    xSemaphoreGive(lock);
}

void grid_forget(uint8_t id) {
    if (!worker || id>=IDS) return;
    xSemaphoreTake(lock,portMAX_DELAY);
    if (layers[id]) {
        ++generation;
        memset(layers[id],0,sizeof(entry_t)*GRAPH_MAX_POSES);
        dirty=true;
    }
    xSemaphoreGive(lock);
}

bool grid_store(uint8_t id, uint16_t index, const slam_pose_t *pose, const scan_t *scan, const scan_t **stored) {
    if (stored) *stored=NULL;
    if (!worker || id>=IDS || index>=GRAPH_MAX_POSES) return false;
    xSemaphoreTake(lock,portMAX_DELAY);
    if (!layers[id] && scan) {
        layers[id]=ram(sizeof(entry_t)*GRAPH_MAX_POSES);
        if (!layers[id]) ESP_LOGE("grid","Insufficient PSRAM for drone %u",id);
    }
    entry_t *e=layers[id] ? &layers[id][index] : NULL;
    bool ok=e && (scan || e->valid);
    if (ok && (!e->valid || memcmp(&e->pose,pose,sizeof *pose))) {
        if (!e->valid) e->scan=*scan;
        e->pose=*pose;
        e->valid=dirty=true;
    }
    /* Layer allocations stay at fixed addresses. Only reset/forget can
     * invalidate scan bytes, both serialized with ICP by the peer mutex. */
    if (ok && stored) *stored=&e->scan;
    xSemaphoreGive(lock);
    return ok;
}

void grid_correct(void) {
    if (!worker) return;
    xSemaphoreTake(lock,portMAX_DELAY);
    entry_t *local=layers[CONFIG_DRONE_ID];
    if (local) for (int i=0;i<GRAPH_MAX_POSES;++i)
        if (local[i].valid) slam_graph_get_pose(i,&local[i].pose);
    dirty=true;
    xSemaphoreGive(lock);
}

bool grid_read(uint8_t image[GRID_BYTES]) {
    if (!worker || !image) return false;
    xSemaphoreTake(lock,portMAX_DELAY);
    bool ok=ready;
    if (ok) memcpy(image,front,GRID_BYTES);
    xSemaphoreGive(lock);
    return ok;
}

/* A viewer can join late. Repeat complete snapshots, never send raw scans. */
static void display(uint32_t session, uint32_t rev) {
    if (!wifi_is_connected()) return;
    /* Select a subset of drones as visualization sources on busy APs. */
#ifdef GRID_VIEWER_MASK
    if (!(GRID_VIEWER_MASK & (UINT32_C(1) << CONFIG_DRONE_ID))) return;
#elif CONFIG_NANOSLAM_CSLAM_ENABLED
    if (!cslam_is_first()) return;
#endif
    struct sockaddr_in dst={.sin_family=AF_INET,.sin_port=htons(5010)};
    if (!inet_aton(CONFIG_HOST_IPV4_ADDR,&dst.sin_addr)) return;
    int sock=socket(AF_INET,SOCK_DGRAM,IPPROTO_UDP);
    if (sock<0) return;
    static struct {
        uint32_t magic, session, revision;
        uint16_t index, total;
        uint8_t drone, group, cm, reserved;
        uint8_t data[1024];
    } pkt;
    _Static_assert(GRID_BYTES%1024==0 && sizeof(pkt)==1044,"grid packet layout");
    pkt.magic=0x31445247;
    pkt.session=session;
    pkt.revision=rev;
    pkt.drone=CONFIG_DRONE_ID;
    pkt.group=group_id;
    pkt.cm=GRID_CM;
    pkt.total=GRID_BYTES/1024;
    for (pkt.index=0;pkt.index<pkt.total;pkt.index++) {
        memcpy(pkt.data,front+pkt.index*1024,1024);
        sendto(sock,&pkt,sizeof pkt,MSG_DONTWAIT,(struct sockaddr *)&dst,sizeof dst);
        vTaskDelay(1);
    }
    close(sock);
}

static void mapping(void *unused) {
    (void)unused;
    static entry_t copy;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(500));
        xSemaphoreTake(lock,portMAX_DELAY);
        uint32_t session=run, rev=revision;
        bool rebuild=dirty, show=ready;
        dirty=false;
        uint32_t gen=generation;
        if (rebuild) {
            memset(snapshot,0,IDS*GRAPH_MAX_POSES*sizeof *snapshot);
            for (int i=0;i<IDS;++i) if (layers[i])
                for (int j=0;j<GRAPH_MAX_POSES;++j) {
                    entry_t *e=&layers[i][j];
                    snapshot[i*GRAPH_MAX_POSES+j]=(snapshot_t){e->valid,e->pose};
                }
        }
        xSemaphoreGive(lock);
        if (rebuild) {
            /* Snapshot poses and membership once. Scan geometry is immutable
             * until a layer reset, which invalidates the entire build. */
            for (int pass=0;pass<2;++pass) {
                occupancy_begin(work,pass!=0);
                for (int id=0;id<IDS;++id) {
                    for (int j=0;j<GRAPH_MAX_POSES;++j) {
                        snapshot_t snap=snapshot[id*GRAPH_MAX_POSES+j];
                        if (!snap.valid) continue;
                        xSemaphoreTake(lock,portMAX_DELAY);
                        bool exists=layers[id]!=NULL;
                        bool valid=exists && layers[id][j].valid;
                        if (valid) copy=layers[id][j];
                        xSemaphoreGive(lock);
                        if (!exists) break;
                        if (!valid) continue;
                        occupancy_add(work,1+id*GRAPH_MAX_POSES+j,&snap.pose,&copy.scan,pass!=0);
                        if (j%8==7) vTaskDelay(1);
                    }
                }
            }
            occupancy_pack(work,back);
            xSemaphoreTake(lock,portMAX_DELAY);
            show=session==run && gen==generation;
            if (show) {
                uint8_t *tmp=front;
                front=back;
                back=tmp;
                rev=++revision;
                ready=true;
            }
            xSemaphoreGive(lock);
        }
        static TickType_t last_preview;
        if (show && (rebuild || xTaskGetTickCount()-last_preview >= pdMS_TO_TICKS(5000))) {
            last_preview=xTaskGetTickCount();
            display(session,rev);
            /* Repeat the same revision so a lost fragment can be filled. */
            display(session,rev);
        }
    }
}

void grid_start(uint8_t group) {
    group_id=group;
    run=esp_random();
    lock=xSemaphoreCreateMutex();
    snapshot=ram(IDS*GRAPH_MAX_POSES*sizeof *snapshot);
    work=ram(sizeof *work);
    front=ram(GRID_BYTES);
    back=ram(GRID_BYTES);
    layers[CONFIG_DRONE_ID]=ram(sizeof(entry_t)*GRAPH_MAX_POSES);
    if (!snapshot || !lock || !work || !front || !back || !layers[CONFIG_DRONE_ID] ||
        xTaskCreatePinnedToCore(mapping,"grid",6144,NULL,1,&worker,0)!=pdPASS) {
        ESP_LOGE("grid","Grid unavailable. Check PSRAM and task memory");
        worker=NULL;
        free(snapshot); free(work); free(front); free(back); free(layers[CONFIG_DRONE_ID]);
        if (lock) vSemaphoreDelete(lock);
    }
}
