#include "spatialmap.hpp"
#include <cmath>
#include <cstring>
#include <cstdlib>
#include "esp_heap_caps.h"
#include "esp_log.h"

static const char* TAG = "SPATIAL_MAP";
static constexpr float DEG2RAD_F = 3.14159265358979323846f / 180.0f;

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
        if (rawDist < m_cfg.minValidDist_mm) continue;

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