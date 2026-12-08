#include "spatialmap.hpp"
#include <cmath>
#include <cstring>
#include <cstdlib>
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "cstdio"
#include "nvs.h"

static const char* TAG = "SPATIAL_MAP";
static constexpr float DEG2RAD_F = 3.14159265358979323846f / 180.0f;
// nazwy do bezpiecznego eksportu do nvs
static constexpr const char* NVS_NS         = "rmb_map";
static constexpr uint32_t    NVS_MAGIC_RAYS = 0x52415953; // "RAYS"
static constexpr uint32_t    NVS_MAGIC_GRID = 0x4D415000; // "MAP"

struct __attribute__((packed)) NvsRaysHeader {
    uint32_t magic;
    uint16_t width;
    uint16_t height;
    float    cellSize_mm;
    uint32_t rayCount;
};

struct __attribute__((packed)) NvsGridHeader {
    uint32_t magic;
    uint16_t width;
    uint16_t height;
    float    cellSize_mm;
    uint32_t rlePairs;
};
// zaokrąglenie (safety-check)
static int16_t clampToI16(float v) {
    if (v > 32767.0f)  return 32767;
    if (v < -32768.0f) return -32768;
    return (int16_t)std::lround(v);
}

SpatialMap::SpatialMap(const SpatialMapConfig &cfg) : m_cfg(cfg) {
    m_mutex = xSemaphoreCreateMutex();
}

SpatialMap::~SpatialMap() {
    if (m_mutex) {
        xSemaphoreTake(m_mutex, portMAX_DELAY);
        freeGridLocked();
        xSemaphoreGive(m_mutex);
        vSemaphoreDelete(m_mutex);
    } else {
        freeGridLocked();
    }
}

void SpatialMap::freeGridLocked() {
    if (m_grid) {
        heap_caps_free(m_grid);
        m_grid = nullptr;
    }
    if (m_rays) {
        heap_caps_free(m_rays);
        m_rays = nullptr;
    }
    m_rayCount = 0;
    m_rayCapacity = 0;
    m_inPsram = false;
}

void SpatialMap::allocateLocked(const SpatialMapConfig &cfg) {
    freeGridLocked();

    if (cfg.widthCells < 10 || cfg.heightCells < 10 || cfg.cellSize_mm < 5.0f) {
        ESP_LOGE(TAG, "Invalid map config: %dx%d, cell=%.1fmm", cfg.widthCells, cfg.heightCells, cfg.cellSize_mm);
        return;
    }

    m_cfg = cfg;
    size_t totalBytes = (size_t)m_cfg.widthCells * (size_t)m_cfg.heightCells;

    // Wymuszenie OCTAL PSRAM
    m_grid = static_cast<uint8_t*>(heap_caps_malloc(totalBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (m_grid) {
        m_inPsram = true;
        ESP_LOGI(TAG, "Allocated %u bytes (%dx%d, %.1fmm) in PSRAM",
                 (unsigned)totalBytes, m_cfg.widthCells, m_cfg.heightCells, m_cfg.cellSize_mm);
    } else {
        // Awaryjnie zwykły RAM, jeśli PSRAM nie jest włączony w menuconfig
        m_grid = static_cast<uint8_t*>(heap_caps_malloc(totalBytes, MALLOC_CAP_8BIT));
        m_inPsram = false;
        if (m_grid) {
            ESP_LOGW(TAG, "PSRAM unavailable! Allocated %u bytes in internal RAM", (unsigned)totalBytes);
        } else {
            ESP_LOGE(TAG, "Failed to allocate %u bytes for SpatialMap!", (unsigned)totalBytes);
            return;
        }
    }

    std::memset(m_grid, CONF_UNKNOWN, totalBytes);

    m_rays = static_cast<MapRay*>(heap_caps_malloc(MAX_RAYS * sizeof(MapRay), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (m_rays) {
        m_rayCapacity = MAX_RAYS;
    } else {
        m_rayCapacity = 0;
        ESP_LOGW(TAG, "PSRAM unavailable for raw rays buffer");
    }
    m_rayCount = 0;
    m_hasLastPath = false;
}
//zapisuje wektor w buforze
void SpatialMap::addRayLocked(float x0_mm, float y0_mm, float x1_mm, float y1_mm, uint8_t hit) {
    if (!m_rays || m_rayCount >= m_rayCapacity) return;
    m_rays[m_rayCount++] = MapRay{
        clampToI16(x0_mm), clampToI16(y0_mm),
        clampToI16(x1_mm), clampToI16(y1_mm),
        hit
    };
}

bool SpatialMap::init() {
    if (!m_mutex) return false;
    xSemaphoreTake(m_mutex, portMAX_DELAY);
    allocateLocked(m_cfg);
    bool ok = (m_grid != nullptr);
    xSemaphoreGive(m_mutex);
    return ok;
}

bool SpatialMap::resize(int widthCells, int heightCells, float cellSize_mm) {
    if (!m_mutex) return false;
    xSemaphoreTake(m_mutex, portMAX_DELAY);
    SpatialMapConfig nextCfg = m_cfg;
    nextCfg.widthCells  = widthCells;
    nextCfg.heightCells = heightCells;
    nextCfg.cellSize_mm = cellSize_mm;
    allocateLocked(nextCfg);
    bool ok = (m_grid != nullptr);
    xSemaphoreGive(m_mutex);
    return ok;
}

void SpatialMap::clear() {
    if (!m_mutex) return;
    xSemaphoreTake(m_mutex, portMAX_DELAY);
    if (m_grid) {
        size_t totalBytes = (size_t)m_cfg.widthCells * (size_t)m_cfg.heightCells;
        std::memset(m_grid, CONF_UNKNOWN, totalBytes);
    }
    m_rayCount = 0;
    m_hasLastPath = false;
    xSemaphoreGive(m_mutex);
}

bool SpatialMap::worldToGrid(float wx_mm, float wy_mm, int &gx, int &gy) const {
    gx = (int)std::floor(wx_mm / m_cfg.cellSize_mm) + (m_cfg.widthCells / 2);
    gy = (int)std::floor(wy_mm / m_cfg.cellSize_mm) + (m_cfg.heightCells / 2);
    return (gx >= 0 && gx < m_cfg.widthCells && gy >= 0 && gy < m_cfg.heightCells);
}

void SpatialMap::gridToWorld(int gx, int gy, float &wx_mm, float &wy_mm) const {
    wx_mm = ((float)(gx - (m_cfg.widthCells / 2)) + 0.5f) * m_cfg.cellSize_mm;
    wy_mm = ((float)(gy - (m_cfg.heightCells / 2)) + 0.5f) * m_cfg.cellSize_mm;
}

void SpatialMap::updateCellLocked(int gx, int gy, int delta) {
    if (!m_grid) return;
    if (gx < 0 || gx >= m_cfg.widthCells || gy < 0 || gy >= m_cfg.heightCells) return;

    uint8_t &cell = m_grid[gy * m_cfg.widthCells + gx];
    int nextVal = (int)cell + delta;
    if (nextVal < 1)   nextVal = 1;
    if (nextVal > 255) nextVal = 255;
    cell = (uint8_t)nextVal;
}

// Algorytm Bresenhama — wyznacza wszystkie kratki wzdłuż wektora (x0,y0) -> (x1,y1)
void SpatialMap::castRayLocked(int x0, int y0, int x1, int y1, bool hitEndpoint, uint8_t hitBoost) {
    int dx = std::abs(x1 - x0);
    int dy = std::abs(y1 - y0);
    int sx = (x0 < x1) ? 1 : -1;
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx - dy;

    int x = x0;
    int y = y0;

    while (true) {
        if (x == x1 && y == y1) {
            if (hitEndpoint) {
                updateCellLocked(x, y, (int)hitBoost);
            } else {
                updateCellLocked(x, y, -(int)m_cfg.missDecrement);
            }
            break;
        }

        // Ustawienie wszystkich kratek domyślnie jako wolnych
        updateCellLocked(x, y, -(int)m_cfg.missDecrement);

        int e2 = 2 * err;
        if (e2 > -dy) { err -= dy; x += sx; }
        if (e2 <  dx) { err += dx; y += sy; }
    }
}

void SpatialMap::markRobotFootprint(const RobotPose &pose) {
    if (!m_mutex || !m_grid) return;
    xSemaphoreTake(m_mutex, portMAX_DELAY);
    //Zapis ścieżki środka robota, hit = 3, co 15mm
    if (!m_hasLastPath) {
        m_lastPathX_mm = pose.x_mm;
        m_lastPathY_mm = pose.y_mm;
        m_hasLastPath = true;
    } else {
        float dx = pose.x_mm - m_lastPathX_mm;
        float dy = pose.y_mm - m_lastPathY_mm;
        if (dx * dx + dy * dy >= 225.0f) { // 15^2 mm^2
            addRayLocked(m_lastPathX_mm, m_lastPathY_mm, pose.x_mm, pose.y_mm, 3);
            m_lastPathX_mm = pose.x_mm;
            m_lastPathY_mm = pose.y_mm;
        }
    }
    int cx, cy;
    if (worldToGrid(pose.x_mm, pose.y_mm, cx, cy)) {
        // Oznaczenie obrysu robota jako wolnego miejsca
        float clearRadius = m_cfg.robotRadius_mm * 0.7f;
        int rCells = (int)std::ceil(clearRadius / m_cfg.cellSize_mm);
        for (int dy = -rCells; dy <= rCells; dy++) {
            for (int dx = -rCells; dx <= rCells; dx++) {
                float distMm = std::sqrt((float)(dx * dx + dy * dy)) * m_cfg.cellSize_mm;
                if (distMm <= clearRadius) {
                    updateCellLocked(cx + dx, cy + dy, -(int)m_cfg.missDecrement);
                }
            }
        }
    }

    xSemaphoreGive(m_mutex);
}

void SpatialMap::updateFromToF(const RobotPose &pose, const ToFManager &tof, const CollisionManager* col) {
    if (!m_mutex || !m_grid) return;
    xSemaphoreTake(m_mutex, portMAX_DELAY);

    const float cosTh = std::cos(pose.theta_rad);
    const float sinTh = std::sin(pose.theta_rad);

    for (int i = 0; i < ToFManager::NUM_SENSORS; i++) {
        if (!tof.isOnline(i)) continue;
        if (col && !col->config.tofEnabled[i]) continue;

        uint16_t rawDist = tof.getDistanceMM(i);
        if (rawDist < m_cfg.minValidDist_mm || rawDist > 2000) continue;

        ToFSensorConfig sc = tof.getSensorConfig(i);

        // Pozycja początkowa czujnika w układzie świata (obrót offsetu o kąt robota)
        float sx_mm = pose.x_mm + sc.offsetX_mm * cosTh - sc.offsetY_mm * sinTh;
        float sy_mm = pose.y_mm + sc.offsetX_mm * sinTh + sc.offsetY_mm * cosTh;

        // Kąt wiązki lasera w układzie świata
        float beamAngle = pose.theta_rad + sc.angle_deg * DEG2RAD_F;

        // Jeśli pomiar mieści się w maxValidDist_mm -> trafienie przeszkody;
        // Jeśli przekracza -> oznaczamy tylko wolną przestrzeń do maxValidDist_mm
        bool hitObstacle = (rawDist <= m_cfg.maxValidDist_mm);
        float beamLen = hitObstacle ? (float)rawDist : (float)m_cfg.maxValidDist_mm;

        float ex_mm = sx_mm + beamLen * std::cos(beamAngle);
        float ey_mm = sy_mm + beamLen * std::sin(beamAngle);

        int gx0, gy0, gx1, gy1;
        worldToGrid(sx_mm, sy_mm, gx0, gy0);
        worldToGrid(ex_mm, ey_mm, gx1, gy1);

        castRayLocked(gx0, gy0, gx1, gy1, hitObstacle, m_cfg.hitIncrement);
        addRayLocked(sx_mm, sy_mm, ex_mm, ey_mm, hitObstacle ? 1 : 0);
    }

    xSemaphoreGive(m_mutex);
}

void SpatialMap::updateFromBumper(const RobotPose &pose, uint8_t bumperHit) {
    if (bumperHit == BUMPER_NONE || !m_mutex || !m_grid) return;
    xSemaphoreTake(m_mutex, portMAX_DELAY);

    auto markAtLocalAngle = [&](float localDeg) {
        float ang = pose.theta_rad + localDeg * DEG2RAD_F;
        float ox = pose.x_mm + m_cfg.robotRadius_mm * std::cos(ang);
        float oy = pose.y_mm + m_cfg.robotRadius_mm * std::sin(ang);
        int gx, gy;
        if (worldToGrid(ox, oy, gx, gy)) {
            // Wykrywanie zderzakowe - 100% pewności
            updateCellLocked(gx, gy, (int)m_cfg.hitIncrement * 2);
            addRayLocked(pose.x_mm, pose.y_mm, ox, oy, 2);
        }
    };

    if (bumperHit == BUMPER_LEFT) {
        markAtLocalAngle(35.0f);
    } else if (bumperHit == BUMPER_RIGHT) {
        markAtLocalAngle(-35.0f);
    } else if (bumperHit == BUMPER_BOTH) {
        markAtLocalAngle(0.0f);
        markAtLocalAngle(20.0f);
        markAtLocalAngle(-20.0f);
    }

    xSemaphoreGive(m_mutex);
}

CellState SpatialMap::getCellState(int gx, int gy) const {
    uint8_t conf = getCellConfidence(gx, gy);
    if (conf <= m_cfg.freeThreshold) return CELL_FREE;
    if (conf >= m_cfg.occThreshold)  return CELL_OBSTACLE;
    return CELL_UNEXPLORED;
}

uint8_t SpatialMap::getCellConfidence(int gx, int gy) const {
    if (!m_mutex || !m_grid) return CONF_UNKNOWN;
    if (gx < 0 || gx >= m_cfg.widthCells || gy < 0 || gy >= m_cfg.heightCells) return CONF_UNKNOWN;

    xSemaphoreTake(m_mutex, portMAX_DELAY);
    uint8_t val = m_grid[gy * m_cfg.widthCells + gx];
    xSemaphoreGive(m_mutex);
    return val;
}

size_t SpatialMap::exportStateGrid(uint8_t* outBuf, size_t maxBytes) const {
    if (!outBuf || !m_mutex || !m_grid) return 0;

    xSemaphoreTake(m_mutex, portMAX_DELAY);
    size_t total = (size_t)m_cfg.widthCells * (size_t)m_cfg.heightCells;
    size_t count = (total < maxBytes) ? total : maxBytes;

    for (size_t i = 0; i < count; i++) {
        uint8_t c = m_grid[i];
        if (c <= m_cfg.freeThreshold)      outBuf[i] = CELL_FREE;
        else if (c >= m_cfg.occThreshold)  outBuf[i] = CELL_OBSTACLE;
        else                               outBuf[i] = CELL_UNEXPLORED;
    }
    xSemaphoreGive(m_mutex);
    return count;
}

SpatialMapStats SpatialMap::getStats() const {
    SpatialMapStats st{};
    if (!m_mutex || !m_grid) return st;

    xSemaphoreTake(m_mutex, portMAX_DELAY);
    size_t total = (size_t)m_cfg.widthCells * (size_t)m_cfg.heightCells;
    st.memoryBytes = total;
    st.inPsram = m_inPsram;

    for (size_t i = 0; i < total; i++) {
        uint8_t c = m_grid[i];
        if (c <= m_cfg.freeThreshold)      st.freeCells++;
        else if (c >= m_cfg.occThreshold)  st.obstacleCells++;
        else                               st.unexploredCells++;
    }
    xSemaphoreGive(m_mutex);
    return st;
}


size_t SpatialMap::getRayCount() const {
    if (!m_mutex) return 0;
    xSemaphoreTake(m_mutex, portMAX_DELAY);
    size_t cnt = m_rayCount;
    xSemaphoreGive(m_mutex);
    return cnt;
}
// Eksporty do .txt (com+web), zapis + odczyt
// Generuje tekstowy eksport i wysyła go
bool SpatialMap::exportTextStream(MapExportMode mode, ExportWriteFn writeFn, void* ctx) const {
    if (!writeFn || !m_mutex) return false;

    char outBuf[512];
    size_t outLen = 0;
    auto flushOut = [&]() -> bool {
        if (outLen == 0) return true;
        bool ok = writeFn(outBuf, outLen, ctx);
        outLen = 0;
        return ok;
    };

    int w = 0, h = 0;
    float cell = 0.0f;
    size_t rayCnt = 0;
    xSemaphoreTake(m_mutex, portMAX_DELAY);
    if (!m_grid) { xSemaphoreGive(m_mutex); return false; }
    w = m_cfg.widthCells;
    h = m_cfg.heightCells;
    cell = m_cfg.cellSize_mm;
    rayCnt = m_rayCount;
    xSemaphoreGive(m_mutex);

    if (mode == MAP_EXPORT_RAYS) {
        int n = snprintf(outBuf, sizeof(outBuf),
            "# MAP_RAYS v1\n# width=%d height=%d cell_mm=%.1f count=%u\n# x0_mm,y0_mm,x1_mm,y1_mm,hit\n",
            w, h, cell, (unsigned)rayCnt);
        if (!writeFn(outBuf, (size_t)n, ctx)) return false;

        MapRay chunk[32];
        for (size_t base = 0; base < rayCnt; base += 32) {
            xSemaphoreTake(m_mutex, portMAX_DELAY);
            if (!m_rays || base >= m_rayCount) { xSemaphoreGive(m_mutex); break; }
            size_t cnt = m_rayCount - base;
            if (cnt > 32) cnt = 32;
            std::memcpy(chunk, &m_rays[base], cnt * sizeof(MapRay));
            xSemaphoreGive(m_mutex);

            for (size_t i = 0; i < cnt; i++) {
                if (outLen > sizeof(outBuf) - 40 && !flushOut()) return false;
                outLen += (size_t)snprintf(outBuf + outLen, sizeof(outBuf) - outLen,
                    "%d,%d,%d,%d,%u\n",
                    (int)chunk[i].x0_mm, (int)chunk[i].y0_mm,
                    (int)chunk[i].x1_mm, (int)chunk[i].y1_mm, (unsigned)chunk[i].hit);
            }
        }
        return flushOut();
    }

    int n = snprintf(outBuf, sizeof(outBuf),
        "# MAP_GRID v1\n# width=%d height=%d cell_mm=%.1f format=raw_u8_1_255\n",
        w, h, cell);
    if (!writeFn(outBuf, (size_t)n, ctx)) return false;

    uint8_t cellChunk[64];
    for (int gy = 0; gy < h; gy++) {
        for (int gxBase = 0; gxBase < w; gxBase += (int)sizeof(cellChunk)) {
            int cnt = w - gxBase;
            if (cnt > (int)sizeof(cellChunk)) cnt = (int)sizeof(cellChunk);

            xSemaphoreTake(m_mutex, portMAX_DELAY);
            if (!m_grid || m_cfg.widthCells != w || m_cfg.heightCells != h) {
                xSemaphoreGive(m_mutex);
                return false;
            }
            std::memcpy(cellChunk, &m_grid[(size_t)gy * w + gxBase], (size_t)cnt);
            xSemaphoreGive(m_mutex);

            for (int i = 0; i < cnt; i++) {
                if (outLen > sizeof(outBuf) - 8 && !flushOut()) return false;
                outLen += (size_t)snprintf(outBuf + outLen, sizeof(outBuf) - outLen,
                    "%u%c", (unsigned)cellChunk[i], (gxBase + i == w - 1) ? '\n' : ',');
            }
        }
    }
    return flushOut();
}
// Eksportuje mapę na COM
bool SpatialMap::exportToSerial(MapExportMode mode) const {
    auto serialWriter = [](const char* data, size_t len, void*) -> bool {
        return std::fwrite(data, 1, len, stdout) == len;
    };
    std::printf("\n--- MAP EXPORT BEGIN (%s) ---\n", mode == MAP_EXPORT_RAYS ? "RAYS" : "GRID");
    bool ok = exportTextStream(mode, serialWriter, nullptr);
    std::printf("--- MAP EXPORT END ---\n");
    std::fflush(stdout);
    return ok;
}
// Zapis do pamięci
bool SpatialMap::saveToNvs(MapExportMode mode) const {
    if (!m_mutex || !m_grid) return false;

    uint8_t* blob = nullptr;
    size_t blobSize = 0;
    const char* key = (mode == MAP_EXPORT_RAYS) ? "rays_raw" : "grid_rle";

    xSemaphoreTake(m_mutex, portMAX_DELAY);
    if (mode == MAP_EXPORT_RAYS) {
        if (!m_rays || m_rayCount == 0) { xSemaphoreGive(m_mutex); return false; }
        blobSize = sizeof(NvsRaysHeader) + m_rayCount * sizeof(MapRay);
        blob = static_cast<uint8_t*>(heap_caps_malloc(blobSize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (blob) {
            NvsRaysHeader hdr { NVS_MAGIC_RAYS, (uint16_t)m_cfg.widthCells, (uint16_t)m_cfg.heightCells, m_cfg.cellSize_mm, (uint32_t)m_rayCount };
            std::memcpy(blob, &hdr, sizeof(hdr));
            std::memcpy(blob + sizeof(hdr), m_rays, m_rayCount * sizeof(MapRay));
        }
    } else {
        size_t total = (size_t)m_cfg.widthCells * (size_t)m_cfg.heightCells;
        blob = static_cast<uint8_t*>(heap_caps_malloc(sizeof(NvsGridHeader) + total * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (blob) {
            uint8_t* dst = blob + sizeof(NvsGridHeader);
            uint32_t pairs = 0;
            for (size_t i = 0; i < total; ) {
                uint8_t val = m_grid[i];
                uint8_t run = 1;
                while (i + run < total && m_grid[i + run] == val && run < 255) run++;
                *dst++ = run;
                *dst++ = val;
                pairs++;
                i += run;
            }
            NvsGridHeader hdr { NVS_MAGIC_GRID, (uint16_t)m_cfg.widthCells, (uint16_t)m_cfg.heightCells, m_cfg.cellSize_mm, pairs };
            std::memcpy(blob, &hdr, sizeof(hdr));
            blobSize = sizeof(NvsGridHeader) + (size_t)pairs * 2;
        }
    }
    xSemaphoreGive(m_mutex);

    if (!blob) return false;

    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        nvs_erase_all(h); // Zwolnienie miejsca w domyślnej partycji NVS (24 KB)
        nvs_commit(h);
        err = nvs_set_blob(h, key, blob, blobSize);
        if (err == ESP_OK) err = nvs_commit(h);
        nvs_close(h);
    }
    heap_caps_free(blob);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS save (%s, %u B) failed: %s", key, (unsigned)blobSize, esp_err_to_name(err));
        return false;
    }
    ESP_LOGI(TAG, "Saved map to NVS (%s, %u bytes)", key, (unsigned)blobSize);
    return true;
}
//Wczytanie z pamięci
bool SpatialMap::loadFromNvs(MapExportMode mode) {
    if (!m_mutex) return false;

    const char* key = (mode == MAP_EXPORT_RAYS) ? "rays_raw" : "grid_rle";
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return false;

    size_t blobSize = 0;
    esp_err_t err = nvs_get_blob(h, key, nullptr, &blobSize);
    if (err != ESP_OK || blobSize == 0) { nvs_close(h); return false; }

    uint8_t* blob = static_cast<uint8_t*>(heap_caps_malloc(blobSize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!blob) { nvs_close(h); return false; }

    err = nvs_get_blob(h, key, blob, &blobSize);
    nvs_close(h);
    if (err != ESP_OK) { heap_caps_free(blob); return false; }

    bool ok = false;
    xSemaphoreTake(m_mutex, portMAX_DELAY);
    if (mode == MAP_EXPORT_RAYS && blobSize >= sizeof(NvsRaysHeader)) {
        NvsRaysHeader hdr;
        std::memcpy(&hdr, blob, sizeof(hdr));
        if (hdr.magic == NVS_MAGIC_RAYS && blobSize >= sizeof(hdr) + (size_t)hdr.rayCount * sizeof(MapRay)) {
            SpatialMapConfig nextCfg = m_cfg;
            nextCfg.widthCells = hdr.width;
            nextCfg.heightCells = hdr.height;
            nextCfg.cellSize_mm = hdr.cellSize_mm;
            allocateLocked(nextCfg);
            if (m_grid && m_rays) {
                size_t cnt = (hdr.rayCount < m_rayCapacity) ? hdr.rayCount : m_rayCapacity;
                std::memcpy(m_rays, blob + sizeof(hdr), cnt * sizeof(MapRay));
                m_rayCount = cnt;
                // Odtworzenie siatki z wczytanych wektorów
                for (size_t i = 0; i < cnt; i++) {
                    if (m_rays[i].hit == 3) {
                        m_lastPathX_mm = m_rays[i].x1_mm;
                        m_lastPathY_mm = m_rays[i].y1_mm;
                        m_hasLastPath = true;
                        continue;
                    }
                    int gx0, gy0, gx1, gy1;
                    worldToGrid(m_rays[i].x0_mm, m_rays[i].y0_mm, gx0, gy0);
                    worldToGrid(m_rays[i].x1_mm, m_rays[i].y1_mm, gx1, gy1);
                    if (m_rays[i].hit == 2) updateCellLocked(gx1, gy1, (int)m_cfg.hitIncrement * 2);
                    else castRayLocked(gx0, gy0, gx1, gy1, m_rays[i].hit == 1, m_cfg.hitIncrement);
                }
                ok = true;
            }
        }
    } else if (mode == MAP_EXPORT_GRID && blobSize >= sizeof(NvsGridHeader)) {
        NvsGridHeader hdr;
        std::memcpy(&hdr, blob, sizeof(hdr));
        if (hdr.magic == NVS_MAGIC_GRID && blobSize >= sizeof(hdr) + (size_t)hdr.rlePairs * 2) {
            SpatialMapConfig nextCfg = m_cfg;
            nextCfg.widthCells = hdr.width;
            nextCfg.heightCells = hdr.height;
            nextCfg.cellSize_mm = hdr.cellSize_mm;
            allocateLocked(nextCfg);
            if (m_grid) {
                size_t total = (size_t)m_cfg.widthCells * (size_t)m_cfg.heightCells;
                const uint8_t* src = blob + sizeof(hdr);
                size_t pos = 0;
                for (uint32_t p = 0; p < hdr.rlePairs && pos < total; p++) {
                    uint8_t run = *src++;
                    uint8_t val = *src++;
                    size_t n = (pos + run <= total) ? run : (total - pos);
                    std::memset(m_grid + pos, val, n);
                    pos += n;
                }
                ok = true;
            }
        }
    }
    xSemaphoreGive(m_mutex);
    heap_caps_free(blob);

    ESP_LOGI(TAG, "Load map from NVS (%s): %s", key, ok ? "OK" : "FAIL");
    return ok;
}