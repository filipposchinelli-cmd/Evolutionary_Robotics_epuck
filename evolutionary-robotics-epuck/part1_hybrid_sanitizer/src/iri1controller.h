#ifndef SANITIZERCONTROLLER_H_
#define SANITIZERCONTROLLER_H_

/******************* INCLUDES ******************/
#include "controller.h"
#include "epuckproximitysensor.h"
#include "reallightsensor.h"
#include "realredlightsensor.h"
#include "realbluelightsensor.h"
#include "batterysensor.h"
#include "contactsensor.h"
#include "groundsensor.h"
#include "wheelsactuator.h"
#include "programmedarena.h"
#include <vector> // For std::vector
#include <string>

/***********************************************/

class CSanitizerController : public CController
{
public: // Added n_rooms_number 
    CSanitizerController(const char* pch_name, CEpuck* pc_epuck, int n_write_to_file, CArena* pcArena = NULL, int n_rooms_number = 0);
    ~CSanitizerController();

    void SimulationStep(unsigned n_step_number, double f_time, double f_step_interval);

private:

    std::string m_sLogFileName;
    int m_nRoomsNumber; // Added for dynamic room count
    char m_cMapMatrix[20][20];
    void UpdateEnvironment();
    void ExecuteBehaviors();
    void Coordinator();

    // Map and Pathfinding
    void UpdateMap();
    void PrintMap();
    void ClearMap();
    std::vector<dVector2> FindBestAStarPath();
    void NavigateByMap(unsigned int un_priority);
    void AvoidObstacles(unsigned int un_priority);
    void EmergencyRefill(unsigned int un_priority);
    void SanitizeRoom(unsigned int un_priority);
    void FindDirtyRoom(unsigned int un_priority);
    void Wander(unsigned int un_priority);


    /* --- SENSORS AND ACTUATORS --- */ 
    CEpuckProximitySensor* m_seProx;
    CRealRedLightSensor*   m_seRedLight;
    CContactSensor*        m_seContact;
    CRealBlueLightSensor*  m_seBlueLight;
    CBatterySensor*        m_seBattery;
    CGroundSensor*         m_seGround;
    CRealLightSensor*      m_seLight;
    CWheelsActuator*       m_acWheels;
    
    /* --- INTERNAL RESOURCES --- */ 
    float m_fBatteryLevel;
    float m_fDetergentLevel;

    const float BATTERY_CRITICAL  = 20.0f;
    const float DETERGENT_CRITICAL = 10.0f;
    const double SPEED             = 700.0; 
    const double SANITIZE_SPEED    = 250.0;

    /* --- VARIABILI DI STATO --- */
    int    m_nWriteToFile;
    double m_fTime;

    double** m_fActivationTable;
    double   m_fLeftSpeed;
    double   m_fRightSpeed;

    const double* m_vProxDirections;
    const double* m_vLightDirections;

    static const int BEHAVIORS = 6; // Updated to include GoToKnownRoom and give unique priorities 

    int m_nSanitizeState;
    int m_nSanitizeTimer;
    int m_nActiveBehaviorLog; 

    /* --- GESTIONE AMBIENTE --- */
    CArena* m_pcArena;

    struct SRoom { // Room structure
        int      state;     // 0=DIRTY, 1=CLEANING, 2=CLEANED
        int      timer;
        bool     bKnown; 
        dVector2 position;  // Θέση αποθηκευμένη την πρώτη επίσκεψη
    };
    SRoom* m_sRooms; // Changed to pointer for dynamic allocation

    // Pathfinding state

    static const int GROUND_HISTORY_SIZE = 10; // Size of the ground sensor history
    std::vector<double> m_minGroundHistory; 
    bool m_bPathfindingActive;
    struct SAStarCell {
        int parentRow, parentCol;
        double f, g, h;
        bool closed;
    };
    std::vector<dVector2> m_currentPath;
    unsigned int m_nCurrentPathIndex;
    int m_nInconsistencyCounter;
    static const int INCONSISTENCY_THRESHOLD = 25;

    // A* Pathfinding (simplified declaration, full implementation would be extensive)
    std::vector<dVector2> FindPathAStar(dVector2 start, dVector2 goal); 
    static int m_nRegisteredRoomsCount; // Static variable to count registered rooms
};

/******************************************************************************/

/******************************************************************************/
/******************************************************************************/

#endif
