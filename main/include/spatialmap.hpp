#pragma once
#include <stdint.h>
#include <stddef.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "odometry.hpp"
#include "tof.hpp"
#include "bumper.hpp"
#include "collision.hpp"

// Uproszczony stan kratki (do wizualizacji na WWW i planowania ścieżki)
enum CellState : uint8_t {
    CELL_UNEXPLORED = 0,
    CELL_FREE       = 1,
    CELL_OBSTACLE   = 2
};

struct SpatialMapConfig {
    int      widthCells       = 200;    // Liczba kratek w osi X
    int      heightCells      = 200;    // Liczba kratek w osi Y
    float    cellSize_mm      = 50.0f;  // Rozmiar boku pojedynczego kwadratu [mm]
    float    robotRadius_mm   = 300.0f; // Promień obudowy robota [mm] (do zderzaków i footprintu)

    uint16_t minValidDist_mm  = 35;     // Odrzuć odbicia bliższe niż
    uint16_t maxValidDist_mm  = 1200;   // Maksymalny wiarygodny zasięg [mm]

    // Parametry probabilistyczne (skala 0..255, 128 = nieodkryte)
    uint8_t  hitIncrement     = 45;     // Wzrost pewności przeszkody przy trafieniu
    uint8_t  missDecrement    = 15;     // Spadek pewności (oznaczenie jako wolne) wzdłuż wiązki
    uint8_t  freeThreshold    = 100;    // <= 100 uznajemy za CELL_FREE
    uint8_t  occThreshold     = 160;    // >= 160 uznajemy za CELL_OBSTACLE
};

struct SpatialMapStats {
    uint32_t freeCells       = 0;
    uint32_t obstacleCells   = 0;
    uint32_t unexploredCells = 0;
    size_t   memoryBytes     = 0;
    bool     inPsram         = false;
};

class SpatialMap {
private:
    static constexpr uint8_t CONF_UNKNOWN = 128;

    SpatialMapConfig m_cfg;
    uint8_t* m_grid = nullptr; // Tablica 1D w PSRAM: m_grid[gy * width + gx]
    bool m_inPsram = false;
    SemaphoreHandle_t m_mutex = nullptr;

    void allocateLocked(const SpatialMapConfig &cfg);
    void freeGridLocked();

    void updateCellLocked(int gx, int gy, int delta);
    void castRayLocked(int x0, int y0, int x1, int y1, bool hitEndpoint, uint8_t hitBoost);

public:
    SpatialMap(const SpatialMapConfig &cfg = {});
    ~SpatialMap();

    bool init();
    bool resize(int widthCells, int heightCells, float cellSize_mm);
    void clear();

    // Konwersja współrzędnych świata [mm] <-> indeks siatki (środek mapy = 0,0)
    bool worldToGrid(float wx_mm, float wy_mm, int &gx, int &gy) const;
    void gridToWorld(int gx, int gy, float &wx_mm, float &wy_mm) const;

    // Aktualizacja mapy na podstawie położenia robota i czujników
    void markRobotFootprint(const RobotPose &pose);
    void updateFromToF(const RobotPose &pose, const ToFManager &tof, const CollisionManager* col = nullptr);
    void updateFromBumper(const RobotPose &pose, uint8_t bumperHit);

    // Odczyt stanu pojedynczej kratki
    CellState getCellState(int gx, int gy) const;
    uint8_t   getCellConfidence(int gx, int gy) const;

    // Wątkowo-bezpieczny eksport całej mapy jako 0/1/2 (np. do wysłania przez WebServer)
    size_t exportStateGrid(uint8_t* outBuf, size_t maxBytes) const;

    SpatialMapConfig getConfig() const { return m_cfg; }
    SpatialMapStats  getStats() const;
    int   getWidth() const     { return m_cfg.widthCells; }
    int   getHeight() const    { return m_cfg.heightCells; }
    float getCellSizeMM() const { return m_cfg.cellSize_mm; }
};