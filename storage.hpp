#pragma once

#include <Arduino.h>

// ============================================================================
// Persistent Non-Volatile Storage (NVS) Configuration Manager
// ============================================================================
struct ConfigStorage {
    /**
     * @brief On first boot, commits all factory defaults to NVS flash.
     *        On all subsequent boots, loads saved settings from NVS into RAM.
     */
    void begin() const;

    /**
     * @brief Saves all current RAM runtime configuration variables into NVS flash.
     */
    void save() const;

    /**
     * @brief Restores all runtime configuration variables to factory defaults
     *        and overwrites NVS flash.
     */
    void resetDefaults() const;
};

// Global storage manager instance (Defined in storage.cpp)
extern ConfigStorage storage;
