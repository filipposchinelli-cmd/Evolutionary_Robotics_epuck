/******************* INCLUDES ******************/
#include <cmath>
#include <algorithm> // Fondamentale per min_element
#include <iostream>
#include <sys/time.h>
#include <cstdlib>
#include <numeric> // Added for std::accumulate
#include <fstream> // Added for file operations
#include <string>  // Added for std::string
#include "iri1controller.h"
#include <vector>
#include "redlightobject.h"
#include "bluelightobject.h"

using namespace std;

/******************************************************************************/
/******************************************************************************/

int CSanitizerController::m_nRegisteredRoomsCount = 0; // Initialize static member
/******************************************************************************/

CSanitizerController::CSanitizerController(const char* pch_name, CEpuck* pc_epuck, int n_write_to_file, CArena* pcArena, int n_rooms_number) 
    : CController(pch_name, pc_epuck)
{
    m_nWriteToFile = true;
    m_pcEpuck = pc_epuck; // Initialization of map Matrix
    for (int i = 0; i < 20; i++) {
        for (int j = 0; j < 20; j++) {
            m_cMapMatrix[i][j] = 'O'; // -1 = Not explored 
        }
    }
	

    /* Sensors and Actuators Initialization */
    m_acWheels    = (CWheelsActuator*)       m_pcEpuck->GetActuator(ACTUATOR_WHEELS);
    m_seProx      = (CEpuckProximitySensor*) m_pcEpuck->GetSensor(SENSOR_PROXIMITY);
    m_seRedLight  = (CRealRedLightSensor*)   m_pcEpuck->GetSensor(SENSOR_REAL_RED_LIGHT);
    m_seContact   = (CContactSensor*)        m_pcEpuck->GetSensor(SENSOR_CONTACT);
    m_seBlueLight = (CRealBlueLightSensor*)  m_pcEpuck->GetSensor(SENSOR_REAL_BLUE_LIGHT);
    m_seBattery   = (CBatterySensor*)        m_pcEpuck->GetSensor(SENSOR_BATTERY);
    m_seGround    = (CGroundSensor*)         m_pcEpuck->GetSensor(SENSOR_GROUND);
    m_seLight     = (CRealLightSensor*)      m_pcEpuck->GetSensor(SENSOR_REAL_LIGHT);

    // Store sensor angles for faster access 
    m_vProxDirections = m_seProx->GetSensorDirections();
    m_vLightDirections = m_seLight->GetSensorDirections();

    /* Internal Resources Initialization */ 
    m_fBatteryLevel   = 100.0f;
    m_fDetergentLevel = 100.0f;

    /* Sanitization FSM Initialization */ 
    m_nSanitizeState = 0;
    m_nSanitizeTimer = 0;

    /* Autonomous Environment and Room Initialization */ 
    m_pcArena = pcArena;
    m_nRoomsNumber = n_rooms_number;
    m_sRooms = new SRoom[m_nRoomsNumber]; // Dynamic allocation 
    for (int i = 0; i < m_nRoomsNumber; i++) {
        m_sRooms[i].state    = 0;
        m_sRooms[i].timer    = 0;
        m_sRooms[i].bKnown   = false;
        m_sRooms[i].position = {0.0, 0.0}; 
    }
    m_nInconsistencyCounter = 0;
    m_bPathfindingActive = false;

    // Inizializza la cronologia delle letture del sensore di terreno
    m_minGroundHistory.reserve(GROUND_HISTORY_SIZE);

    /* Activation Table Creation for the behaviors */ 
    m_fActivationTable = new double*[BEHAVIORS];
    for (int i = 0; i < BEHAVIORS; i++) {
        m_fActivationTable[i] = new double[4];
        m_fActivationTable[i][0] = 0.0;
        m_fActivationTable[i][1] = 0.0;
        m_fActivationTable[i][2] = 0.0;
        m_fActivationTable[i][3] = 0.0; // Weight 
    }

    m_fLeftSpeed = 0.0;
    m_fRightSpeed = 0.0;
    m_nActiveBehaviorLog = 0;

    // Generate a unique log filename for each simulation run
    int runNumber = 0;
    std::ifstream inFile("outputFiles/log_run_counter.txt");
    if (inFile.is_open()) {
        inFile >> runNumber;
        inFile.close();
    }

    runNumber++; // Increment for new execution

    std::ofstream outFile("outputFiles/log_run_counter.txt");
    if (outFile.is_open()) {
        outFile << runNumber;
        outFile.close();
    } else {
        std::cerr << "Warning: Impossible to write to outputFiles/log_run_counter.txt. Log files might be overwritten." << std::endl;
    }
	
    char buffer[256];
    sprintf(buffer, "outputFiles/robot_log_%d.txt", runNumber);
    m_sLogFileName = buffer;

    std::cout << "Logging to: " << m_sLogFileName << std::endl;
}

/******************************************************************************/
/******************************************************************************/

CSanitizerController::~CSanitizerController()
{
    for (int i = 0; i < BEHAVIORS; i++) {
        delete [] m_fActivationTable[i];
    }
    delete [] m_sRooms; // Deallocate dynamically created array
    delete [] m_fActivationTable;
}

/******************************************************************************/
/******************************************************************************/

void CSanitizerController::SimulationStep(unsigned n_step_number, double f_time, double f_step_interval)
{
    m_fTime = f_time;

    /* 0. Autonomous Environment Update */ 
    UpdateEnvironment();

    /* 0.5. Update Internal Map */ 
    UpdateMap();

    /* 1. Internal Resources Update */
    double* batteryReading = m_seBattery->GetSensorReading(m_pcEpuck);
    m_fBatteryLevel = batteryReading[0] * 100.0f; // Scaled to percentage

    /* 2. Execute Behaviors */ 
    ExecuteBehaviors();

    /* 3. Coordinator: Selection of highest priority behavior */ 
    Coordinator();

    /* 4. Sensor Readings for Log and Dashboard */
    double* prox = m_seProx->GetSensorReading(m_pcEpuck);
    double maxP = 0; for(int i=0; i<m_seProx->GetNumberOfInputs(); i++) if(prox[i]>maxP) maxP=prox[i];

    double* red = m_seRedLight->GetSensorReading(m_pcEpuck);
    double maxR = 0; for(int i=0; i<m_seRedLight->GetNumberOfInputs(); i++) if(red[i]>maxR) maxR=red[i];

    double* blue = m_seBlueLight->GetSensorReading(m_pcEpuck);
    double maxB = 0; for(int i=0; i<m_seBlueLight->GetNumberOfInputs(); i++) if(blue[i]>maxB) maxB=blue[i];

    double* light = m_seLight->GetSensorReading(m_pcEpuck); 
    double maxL = 0; for(int i=0; i<m_seLight->GetNumberOfInputs(); i++) if(light[i]>maxL) maxL=light[i];

    double* ground = m_seGround->GetSensorReading(m_pcEpuck);
    double minGround = 1.0; for(int i=0; i<m_seGround->GetNumberOfInputs(); i++) if(ground[i]<minGround) minGround=ground[i];
    int isBlackGround = (minGround < 0.5) ? 1 : 0;

    double* cont = m_seContact->GetSensorReading(m_pcEpuck);
    double maxC = 0; for(int i=0; i<m_seContact->GetNumberOfInputs(); i++) if(cont[i]>maxC) maxC=cont[i];

    /* 5. Log Data for MATLAB (every 10 steps) */ 
    if (m_nWriteToFile && (n_step_number % 10 == 0)) {
        FILE* fileLog = fopen(m_sLogFileName.c_str(), "a"); // Use unique file name
        if (fileLog) {
            fprintf(fileLog, "%2.4f\t%2.4f\t%2.4f\t%2.4f\t%2.4f\t%d\t%2.4f\t%2.4f\t%2.4f\t%2.4f\t%2.4f\t%d\n", 
                    m_fTime, 
                    m_pcEpuck->GetPosition().x, 
                    m_pcEpuck->GetPosition().y, 
                    m_fBatteryLevel, 
                    m_fDetergentLevel, 
                    m_nActiveBehaviorLog,
                    maxP,
                    maxC,
                    maxL,
                    maxR,
                    maxB,
                    isBlackGround);
            fclose(fileLog);
        }
    }

    /* 6. Movement Actuation */ 
    m_acWheels->SetSpeed(m_fLeftSpeed, m_fRightSpeed);

    /* 7. Debug Dashboard continuous printing */
    printf("\r[Step %5d] Bat:%3.0f%% Det:%3.0f%% | Prx:%.2f Cnt:%.0f Red:%.2f Blu:%.2f Yel:%.2f Grnd:%.2f | Act: ", 
            n_step_number, m_fBatteryLevel, m_fDetergentLevel, maxP, maxC, maxR, maxB, maxL, minGround);
    
    if (m_fActivationTable[0][2] > 0) printf("AVO ");
    if (m_fActivationTable[1][2] > 0) printf("REF "); // EmergencyRefill 
    if (m_fActivationTable[2][2] > 0) printf("SAN(%d) ", m_nSanitizeState);
    if (m_fActivationTable[3][2] > 0) printf("FND ");
    if (m_fActivationTable[4][2] > 0) printf("WAN ");
    
    printf("| R: "); // Room status display 
    for(int i=0; i<m_nRoomsNumber; i++) { // Use dynamic room count
        const char* known = m_sRooms[i].bKnown ? "*" : "?";
        if (m_sRooms[i].state == 0) printf("%d%s:DRTY ", i+1, known); 
        else if (m_sRooms[i].state == 1) printf("%d%s:CLN  ", i+1, known);
        else if (m_sRooms[i].state == 2) printf("%d%s:OK(%d) ", i+1, known, m_sRooms[i].timer);
    }
    printf(" | Reg. Rooms: %d", CSanitizerController::m_nRegisteredRoomsCount); // Display registered rooms count
    
    printf("          "); // Spaces to clear any remaining characters from previous line
    fflush(stdout); 
}

/******************************************************************************/
/******************************************************************************/

void CSanitizerController::UpdateEnvironment()
{
    if (!m_pcArena) return;

    vector<CRedLightObject*> redLights = m_pcArena->GetRedLightObject(); 
    vector<CBlueLightObject*> blueLights = m_pcArena->GetBlueLightObject(); 

    // Check status of each room to evolve autonomously 
    for (size_t i = 0; i < m_nRoomsNumber && i < redLights.size() && i < blueLights.size(); i++) {
        
        switch(m_sRooms[i].state) {
            case 0: // DIRTY: Red is on. Waiting for the robot to turn it off by cleaning. 
                if (redLights[i]->GetStatus() == 0) { 
                    m_sRooms[i].state = 1; // The robot just deactivated the red light! Transition to CLEANING 
                }
                break;
            case 1: // CLEANING: Transition. Waiting for the robot to turn on the blue light at the end of cleaning. 
                if (blueLights[i]->GetStatus() == 1) { 
                    m_sRooms[i].state = 2;
                    m_sRooms[i].timer = 1500; // Room timer 
                }
                break;
            case 2: // CLEANED: 25 second timer in progress... 
                m_sRooms[i].timer--;
                if (m_sRooms[i].timer <= 0) {
                    blueLights[i]->Switch(0); // The environment TURNS OFF blue autonomously 
                    redLights[i]->Switch(1);  // The environment TURNS ON red autonomously! 
                    m_sRooms[i].state = 0;    // The room returns to dirty 
                    std::printf("\nRoom %ld: Timer expired. Blue light OFF, red light ON. DIRTY again.\n", i + 1);
                }
                break;
        }
    }
}

/******************************************************************************/
/******************************************************************************/

void CSanitizerController::ExecuteBehaviors()
{
    // Reset activation flags
    for (int i = 0; i < BEHAVIORS; i++) {
        m_fActivationTable[i][2] = 0.0; 
    }

    // Set default weights (Avoid and Find will be dynamically overwritten) 
    m_fActivationTable[0][3] = 4.0; // AvoidObstacles 
    m_fActivationTable[1][3] = 3.5; // EmergencyRefill 
    m_fActivationTable[2][3] = 3.0; // SanitizeRoom 
    m_fActivationTable[3][3] = 2.5; // NavigateByMap 
    m_fActivationTable[4][3] = 2.0; // FindDirtyRoom 
    m_fActivationTable[5][3] = 1.0; // Wander 

    // Turn off default LEDs (they will be turned on by behaviors) 
    m_pcEpuck->SetAllColoredLeds(LED_COLOR_BLACK);

    // Call with corresponding indices 
    AvoidObstacles(0);
    Wander(5);
    SanitizeRoom(2); 
    NavigateByMap(3); // Inserisci qui l'A* se lo hai aggiunto
    FindDirtyRoom(4); 
    EmergencyRefill(1);
 
}

/******************************************************************************/
/******************************************************************************/

void CSanitizerController::Coordinator()
{
    m_fLeftSpeed = 0.0;
    m_fRightSpeed = 0.0;
    double fTotalWeight = 0.0;

    int nHighestPriorityBehavior = BEHAVIORS - 1; 
    bool bFoundHighest = false;

    // Weighted sum of active behavior outputs
    for (int i = 0; i < BEHAVIORS; i++) { 
        if (m_fActivationTable[i][2] == 1.0) {
            if (!bFoundHighest) {
                nHighestPriorityBehavior = i; // Track main behavior 
                bFoundHighest = true;
            }
            double fWeight = m_fActivationTable[i][3]; // Dynamic weight 
            m_fLeftSpeed += m_fActivationTable[i][0] * fWeight;
            m_fRightSpeed += m_fActivationTable[i][1] * fWeight;
            fTotalWeight += fWeight;
        }
    }
	
    // Weighted average to get final robot speeds
    if (fTotalWeight > 0.0) {
        m_fLeftSpeed /= fTotalWeight;
        m_fRightSpeed /= fTotalWeight;
    }

    
    /* Index translation for MATLAB log file */ 
    switch(nHighestPriorityBehavior) {
        case 0: m_nActiveBehaviorLog = 5; break; // AVOID (Priority 0)
        case 1: m_nActiveBehaviorLog = 4; break; // REFILL (Priority 1)
        case 2: m_nActiveBehaviorLog = 3; break; // SANITIZE (Priority 2)
        case 3: m_nActiveBehaviorLog = 2; break; // GOTO_KNOWN_ROOM (Priority 3)
        case 4: m_nActiveBehaviorLog = 1; break; // FIND_DIRTY_ROOM (Priority 4)
        case 5: m_nActiveBehaviorLog = 0; break; // WANDER (Priority 5)
    }
}

/******************************************************************************/
/* BEHAVIOR 0: AVOID OBSTACLES                                                */
/******************************************************************************/
void CSanitizerController::AvoidObstacles(unsigned int un_priority)
	{
    // Deactivate during spiral sanitization to allow touching walls
    if (m_nSanitizeState == 1) {
        m_fActivationTable[un_priority][2] = 0.0;
        return;
    }

    double* prox = m_seProx->GetSensorReading(m_pcEpuck);
	
    double fMaxProx = 0.0;
    dVector2 vRepelent = {0.0, 0.0};

    for (int i = 0; i < m_seProx->GetNumberOfInputs(); i++) {
        vRepelent.x += prox[i] * cos(m_vProxDirections[i]);
        vRepelent.y += prox[i] * sin(m_vProxDirections[i]);
        if (prox[i] > fMaxProx) fMaxProx = prox[i];
    }

    // Weight proportional to maximum proximity reading 
    double fAvoidWeight = fMaxProx * 4.0;
    if (fAvoidWeight > 4.0) fAvoidWeight = 4.0;
    m_fActivationTable[un_priority][3] = fAvoidWeight;

    if (fMaxProx > 0.3) {
        m_pcEpuck->SetAllColoredLeds(LED_COLOR_RED); // Red LED during Avoid 
        
        // Direction diametrically opposite to repellent vector
        float fRepelent = atan2(vRepelent.y, vRepelent.x) - M_PI;
        while (fRepelent > M_PI) fRepelent -= 2 * M_PI;
        while (fRepelent < -M_PI) fRepelent += 2 * M_PI;

        // Steering controller to follow escape direction
        double fVLinear = SPEED * cos(fRepelent / 2);
        double fVAngular = fRepelent;
        double fC1 = SPEED / M_PI;

        m_fActivationTable[un_priority][0] = fVLinear - fC1 * fVAngular;
        m_fActivationTable[un_priority][1] = fVLinear + fC1 * fVAngular;
        m_fActivationTable[un_priority][2] = 1.0;
    }
}

/******************************************************************************/
/* BEHAVIOR 1: EMERGENCY REFILL                                               */
/******************************************************************************/
void CSanitizerController::EmergencyRefill(unsigned int un_priority)
	{
    static bool bEmergencyState = false;

    // Enter emergency if levels are critical 
    if (m_fBatteryLevel < BATTERY_CRITICAL || m_fDetergentLevel < DETERGENT_CRITICAL) {
        bEmergencyState = true; 
    }

    // Exit emergency only when both are at 100%
    if (m_fBatteryLevel >= 99.0f && m_fDetergentLevel >= 99.0f) {
        bEmergencyState = false;
    }

    if (bEmergencyState) {
        m_pcEpuck->SetAllColoredLeds(LED_COLOR_YELLOW); // Yellow for emergency 
        
        /* Use the general light to orient towards the charging station */ 
        double* light = m_seLight->GetSensorReading(m_pcEpuck);
        
        dVector2 vAttractive = {0.0, 0.0};
        double maxLight = 0.0;
        for (int i = 0; i < m_seLight->GetNumberOfInputs(); i++) {
            vAttractive.x += light[i] * cos(m_vLightDirections[i]);
            vAttractive.y += light[i] * sin(m_vLightDirections[i]);
            if (light[i] > maxLight) maxLight = light[i];
        }
        double* ground = m_seGround->GetSensorReading(m_pcEpuck);
        double minGround = 1.0; 
        for (int i = 0; i < m_seGround->GetNumberOfInputs(); i++) {
            if (ground[i] < minGround) minGround = ground[i];
        }
        // Inhibitor of other behaviors near the station
        if (maxLight > 0.7 || minGround < 0.5) {
            m_fActivationTable[0][2] = 0.0; // Deactivate AvoidObstacles
            m_fActivationTable[2][2] = 0.0; // Deactivate SanitizeRoom
            m_fActivationTable[3][2] = 0.0; // Deactivate FindDirtyRoom 
            m_fActivationTable[4][2] = 0.0; // Deactivate Wander
            
            // Reset FSM to prevent getting stuck
            if (m_nSanitizeState == 1 || m_nSanitizeState == 4) {
                m_nSanitizeState = 0;
                m_nSanitizeTimer = 0;
            }
        }

        m_fActivationTable[un_priority][2] = 1.0;
        m_fActivationTable[un_priority][3] = 5.0; // Absolute priority 

        /* Search for the black floor (Ground < 0.1) located under the yellow light */ 
        if (minGround < 0.2) {
            m_fActivationTable[un_priority][0] = 0.0;
            m_fActivationTable[un_priority][1] = 0.0;
                
            m_fDetergentLevel += 0.05f;
            
            if (m_fDetergentLevel > 100.0f) m_fDetergentLevel = 100.0f;
        } else {

            float fAttractiveAngle = atan2(vAttractive.y, vAttractive.x);
			
            // Slow down as light intensifies
            double fVLinear = SPEED * cos(fAttractiveAngle / 2.0) * (1.0 - maxLight);
            if (fVLinear < 80.0) fVLinear = 80.0; 
            
            double fVAngular = fAttractiveAngle;
            if (maxLight > 0.90) { 
                fVAngular = 0.0; 
            }
            
            double fC1 = SPEED / M_PI;

            m_fActivationTable[un_priority][0] = fVLinear - fC1 * fVAngular;
            m_fActivationTable[un_priority][1] = fVLinear + fC1 * fVAngular;
        }
    }
}

/******************************************************************************/
/* BEHAVIOR 2: SANITIZE ROOM (FSM)                                            */
/******************************************************************************/
void CSanitizerController::SanitizeRoom(unsigned int un_priority)
	{
    if (m_fBatteryLevel < BATTERY_CRITICAL || m_fDetergentLevel < DETERGENT_CRITICAL) {
        m_fActivationTable[un_priority][2] = 0.0;
        return; 
    }
	
    double* redLight = m_seRedLight->GetSensorReading(m_pcEpuck);
    double maxRed = 0.0;
    dVector2 vAt = {0.0, 0.0};

    for (int i = 0; i < m_seRedLight->GetNumberOfInputs(); i++) {
        vAt.x += redLight[i] * cos(m_vLightDirections[i]);
        vAt.y += redLight[i] * sin(m_vLightDirections[i]);
        if (redLight[i] > maxRed) maxRed = redLight[i];
    }
    
    double* contact = m_seContact->GetSensorReading(m_pcEpuck);
    double maxC = 0.0; 
    for (int i = 0; i < m_seContact->GetNumberOfInputs(); i++) {
        if (contact[i] > maxC) maxC = contact[i];
    }

    if ((maxRed > 0.9 && m_fDetergentLevel > 20) || m_nSanitizeState > 0) {
        m_fActivationTable[un_priority][2] = 1.0;
        m_fActivationTable[un_priority][3] = 5.0;

        m_fActivationTable[0][2] = 0.0; // Suppress AvoidObstacles
        m_fActivationTable[1][2] = 0.0;
        m_fActivationTable[3][2] = 0.0; // Suppress GoToKnownRoom 
        m_fActivationTable[4][2] = 0.0; // Suppress FindDirtyRoom 
        m_fActivationTable[5][2] = 0.0; // Suppress Wander

        vector<CRedLightObject*> redLights = m_pcArena->GetRedLightObject();
        vector<CBlueLightObject*> blueLights = m_pcArena->GetBlueLightObject();
        static int currentRoomIndex = -1; 

        switch(m_nSanitizeState) {
            case 0: { // Precise approach and Trigger phase 
                if (maxRed >= 0.92) { 
                    m_fActivationTable[un_priority][0] = 0.0;
                    m_fActivationTable[un_priority][1] = 0.0;

                    if (redLights.empty() || blueLights.empty() || redLights.size() != blueLights.size()) {
                        return;
                    }

                    currentRoomIndex = -1; 
                    double minDist = 99999.0;
                    dVector2 robotPos = m_pcEpuck->GetPosition();

                    for (size_t i = 0; i < redLights.size(); ++i) {
                        if (redLights[i]->GetStatus() == 1) {
                            dVector2 lp; redLights[i]->GetCenter(&lp);
                            double d = sqrt(pow(robotPos.x - lp.x, 2) + pow(robotPos.y - lp.y, 2));

                            if (d < minDist) {
                                minDist = d;
                                currentRoomIndex = (int)i;
                            }
                        }
                    }

                    if (currentRoomIndex != -1 && minDist < 1.0) { // Only engage if close enough 
                        redLights[currentRoomIndex]->Switch(0); 
                        m_nSanitizeState = 4; // Wait before spiral
                        m_nSanitizeTimer = 0;
                        std::printf("\n---> [EVENT] Room %d engaged (Dist: %.2f). Red light OFF. Starting spiral...\n", currentRoomIndex + 1, minDist);
                        
                        if (!m_sRooms[currentRoomIndex].bKnown) {
                            m_sRooms[currentRoomIndex].bKnown   = true;
                            m_sRooms[currentRoomIndex].position = robotPos;
                            CSanitizerController::m_nRegisteredRoomsCount++; // Increment the static counter
                            std::printf("~~~~~~~~~~~~~~~~~~~~~~~ Room %d saved: (%.3f, %.3f) ~~~~~~~~~~~~~~~~~~~~~~~\n", currentRoomIndex + 1, robotPos.x, robotPos.y);
                        }                        
                    } else {
                        m_nSanitizeState = 0;
                        m_fActivationTable[un_priority][2] = 0.0;
                    }
                } else {
                    float fAtA = atan2(vAt.y, vAt.x);
                    double vL = (SPEED * cos(fAtA / 2.0) * (1.0 - maxRed) < 80.0 ? 80.0 : SPEED * cos(fAtA / 2.0) * (1.0 - maxRed));
                    double vA = (maxRed > 0.90 ? 0.0 : fAtA); 
                    
                    double fC1 = SPEED / M_PI;

                    m_fActivationTable[un_priority][0] = vL - fC1 * vA;
                    m_fActivationTable[un_priority][1] = vL + fC1 * vA;
                }
                break;
            } 
            case 1: { // Spiral Cleaning Movement 
                m_nSanitizeTimer++;
                double fwd = (50.0 + m_nSanitizeTimer * 2.5 > SANITIZE_SPEED ? SANITIZE_SPEED : 50.0 + m_nSanitizeTimer * 2.5);
                m_fActivationTable[un_priority][0] = fwd;
                m_fActivationTable[un_priority][1] = fwd + 200;
                m_fDetergentLevel -= 0.05f;
                if (maxC > 0.5) {
                    m_nSanitizeState = 2;
                    std::printf("\n---> [EVENT] Contact. Spiral finished.\n"); 
                }
                break;
            }
            case 2: // Turning on blue
                m_fActivationTable[un_priority][0] = 0.0;
                m_fActivationTable[un_priority][1] = 0.0;
                std::printf("Robot in Room %d: Turning blue light ON.\n", currentRoomIndex + 1); 
                if (currentRoomIndex != -1 && blueLights[currentRoomIndex]->GetStatus() == 0) {
                    blueLights[currentRoomIndex]->Switch(1);
                }
                m_nSanitizeState = 3;
                break;
            case 3: // Return to base state 
                m_nSanitizeState = 0;
                currentRoomIndex = -1;
                m_fActivationTable[un_priority][2] = 0.0;
                break; 
            case 4: { // Wait phase
                m_fActivationTable[un_priority][0] = 0.0; 
                m_fActivationTable[un_priority][1] = 0.0; 
                if (++m_nSanitizeTimer >= 100) { 
                    m_nSanitizeState = 1; 
                    m_nSanitizeTimer = 0; 
                    std::printf("Starting spiral.\n");
                }
                break;
            }
        }
    }
}

/******************************************************************************/
/* BEHAVIOR 3: FIND DIRTY ROOM                                                */
/******************************************************************************/
void CSanitizerController::FindDirtyRoom(unsigned int un_priority)
{
    if (m_fDetergentLevel <= 0) return;
    double* rl = m_seRedLight->GetSensorReading(m_pcEpuck);
    double maxR = 0.0; dVector2 vA = {0.0, 0.0}; bool detected = false;

    for (int i = 0; i < m_seRedLight->GetNumberOfInputs(); i++) {
        vA.x += rl[i] * cos(m_vLightDirections[i]); 
        vA.y += rl[i] * sin(m_vLightDirections[i]); 
        if (rl[i] > maxR) maxR = rl[i];
        if (rl[i] > 0.0) detected = true;
    }

    if (detected) {
        m_fActivationTable[un_priority][2] = 1.0; 
        m_fActivationTable[un_priority][3] = (maxR * 3.0 > 3.0 ? 3.0 : maxR * 3.0);
        float fA = atan2(vA.y, vA.x);
        m_fActivationTable[un_priority][0] = SPEED * cos(fA / 2.0) - (SPEED/M_PI) * fA;
        m_fActivationTable[un_priority][1] = SPEED * cos(fA / 2.0) + (SPEED/M_PI) * fA;
    }
}

/******************************************************************************/
/* BEHAVIOR 4: WANDER                                                         */
/******************************************************************************/
void CSanitizerController::Wander(unsigned int un_priority)
{
    static int tw = 0; 
    static double sl = SPEED, sr = SPEED; 

    if (++tw > 20) { // Randomly changes gait every 20 simulation steps 
        sl = SPEED * (0.2 + ((double)rand()/RAND_MAX)*0.8); // Generates a random variation factor for the left and right wheel (e.g., between 0.8 and 1.2) 
        sr = SPEED * (0.2 + ((double)rand()/RAND_MAX)*0.8); // Generates a random variation factor for the left and right wheel (e.g., between 0.8 and 1.2) 
        tw = 0; // Randomly changes gait every 20 simulation steps 
    }
	
    m_fActivationTable[un_priority][0] = sl; 
    m_fActivationTable[un_priority][1] = sr; 
    m_fActivationTable[un_priority][2] = 1.0;
}
void CSanitizerController::ClearMap()
{
    // Reinizializza l'intera matrice a 'O' (Ostacolo/Sconosciuto)
    for (int i = 0; i < 20; i++) {
        for (int j = 0; j < 20; j++) {
            m_cMapMatrix[i][j] = 'O';
        }
    }
}

void CSanitizerController::PrintMap()
{
    ::printf("\n--- Mappa Attuale ---\n");
    for (int i = 19; i >= 0; i--) { // Itera dalla riga più alta (19) alla più bassa (0)
        for (int j = 0; j <= 19; j++) { // Itera dalla colonna più a sinistra (0) alla più a destra (19)
            ::printf("%c ", m_cMapMatrix[i][j]); // Stampa il carattere della cella
        }
        ::printf("\n");
    }
    ::printf("---------------------\n");
}


void CSanitizerController::UpdateMap()
{
    // 1. Retrieve the robot's real position 
    double posX = m_pcEpuck->GetPosition().x;
    double posY = m_pcEpuck->GetPosition().y;

    // 2. Coordinate conversion (from meters to 0-19 indices) 
    int col = (int)((posX + 1.5) / 0.15);
    int row = (int)((posY + 1.5) / 0.15);

    // 3. Blocco di sicurezza (Clamp)
    if (col < 0) col = 0;
    if (col > 19) col = 19;
    if (row < 0) row = 0;
    if (row > 19) row = 19;
	
    // 4. Ground Sensor Reading 
    double* ground = m_seGround->GetSensorReading(m_pcEpuck);
    double minGround = 1.0;
    for (int i = 0; i < m_seGround->GetNumberOfInputs(); i++) {
        if (ground[i] < minGround) minGround = ground[i];
    }
	
    // 5. Lettura Sensore Luce Rossa
    double* redLight = m_seRedLight->GetSensorReading(m_pcEpuck);
    double maxRed = 0.0;
    for (int i = 0; i < m_seRedLight->GetNumberOfInputs(); i++) {
        if (redLight[i] > maxRed) maxRed = redLight[i];
    }

    // 7. INCONSISTENCY CONTROL 
    bool bInconsistency = false;
    char currentChar = m_cMapMatrix[row][col];

        // If the map says Black Station ('N') 
        if (currentChar == 'N' && minGround >=0.5) {
                bInconsistency = true;
                ::printf("\nINCONGRUENZA DEL TERRENO NERO (con cronologia)\n");
            }

    // Apply inconsistency management logic 
    if (bInconsistency) {
        m_nInconsistencyCounter++;
        if (m_nInconsistencyCounter >= INCONSISTENCY_THRESHOLD) { 
            ::printf("!!! Rilevate troppe incongruenze. Reset della mappa. !!!\n");
            ClearMap(); // Resetta l'intera mappa
            m_nInconsistencyCounter = 0; // Resetta il contatore dopo il reset della mappa
        }
    } else {
        // Se non c'è incongruenza, resetta il contatore
        m_nInconsistencyCounter = 0;
    }
	
    // 7. UPDATE AND PRINT 
    bool bPrintNeeded = false;

    if (maxRed > 0.85) {
        // If there is a red light and the cell was not already 'P' 
        if (m_cMapMatrix[row][col] != 'P') {
            m_cMapMatrix[row][col] = 'P';
            bPrintNeeded = true; // Trigger for printing 
        }
    } 
    else if (minGround < 0.2) {
        // If there is black ground and the cell was not already 'N' 
        if (m_cMapMatrix[row][col] != 'N') {
            m_cMapMatrix[row][col] = 'N';
            bPrintNeeded = true; // Trigger for printing 
        }
    } 
    else {
        // Spazio bianco calpestabile
        if (m_cMapMatrix[row][col] != 'P' && m_cMapMatrix[row][col] != 'N') {
            m_cMapMatrix[row][col] = 'B';
        }
    }

    // Print to terminal only if we discovered a new P or N 
    if (bPrintNeeded) {
        PrintMap();
    }
}
std::vector<dVector2> CSanitizerController::FindBestAStarPath()
{
    std::vector<dVector2> path; 

    // 1. Posizione di partenza nella griglia
    double posX = m_pcEpuck->GetPosition().x;
    double posY = m_pcEpuck->GetPosition().y;
    int startCol = (int)((posX + 1.5) / 0.15);
    int startRow = (int)((posY + 1.5) / 0.15);

    if (startCol < 0) startCol = 0; if (startCol > 19) startCol = 19;
    if (startRow < 0) startRow = 0; if (startRow > 19) startRow = 19;

    // 2. Determina il Target (Emergenza o Pulizia)
    char targetMode = 'P';
    if (m_fBatteryLevel < 20.0f || m_fDetergentLevel < 20.0f) {
        targetMode = 'N';
    }

    // 3. Find the target intelligently 
    int goalRow = -1, goalCol = -1; 
    double minDist = 99999.0;
    
    if (targetMode == 'N') {
        // MODO EMERGENZA: Cerca la stazione di ricarica ('N') leggendo la matrice
        for (int r = 0; r < 20; r++) {
            for (int c = 0; c < 20; c++) {
                if (m_cMapMatrix[r][c] == 'N') {
                    double dist = sqrt(pow(startRow - r, 2) + pow(startCol - c, 2));
                    if (dist < minDist) {
                        minDist = dist;
                        goalRow = r;
                        goalCol = c;
                    }
                }
            }
        }
    } else {
        // EXPLORATION MODE: Use room memory (m_sRooms) instead of visual map! 
        for (int i = 0; i < m_nRoomsNumber; i++) {
            // Select only rooms already discovered and currently DIRTY (state == 0) 
            if (m_sRooms[i].bKnown == true && m_sRooms[i].state == 0) { 
				
                // Converte le coordinate spaziali salvate nella memoria della stanza in indici matrice
                int r = (int)((m_sRooms[i].position.y + 1.5) / 0.15);
                int c = (int)((m_sRooms[i].position.x + 1.5) / 0.15);
                
                // Clamp di sicurezza
                if (r < 0) r = 0; if (r > 19) r = 19;
                if (c < 0) c = 0; if (c > 19) c = 19;

                // Calculate which of these dirty rooms is the closest 
                double dist = sqrt(pow(startRow - r, 2) + pow(startCol - c, 2));
                if (dist < minDist) {
                    minDist = dist;
                    goalRow = r;
                    goalCol = c;
                }
            }
        }
    }
	
    // If there are no valid targets (no dirty rooms left or 'N' station not found) 
    if (goalRow == -1) return path;

    // If we are already on top of the target 
    if (startRow == goalRow && startCol == goalCol) return path;

    // ---------------------------------------------------------
    // 4. ALGORITMO A* (Esplorazione Griglia 20x20)
    // ---------------------------------------------------------
        SAStarCell cellDetails[20][20];
    for (int r = 0; r < 20; r++) {
        for (int c = 0; c < 20; c++) {
            cellDetails[r][c].parentRow = -1;
            cellDetails[r][c].parentCol = -1;
            cellDetails[r][c].f = 99999.0;
            cellDetails[r][c].g = 99999.0;
            cellDetails[r][c].h = 99999.0;
            cellDetails[r][c].closed = false;
        }
    }
	
    // Open list vector containing <f_cost, <row, col>> 
    std::vector<std::pair<double, std::pair<int, int>>> openList;

    // Initialize the starting node 
    cellDetails[startRow][startCol].f = 0.0;
    cellDetails[startRow][startCol].g = 0.0;
    cellDetails[startRow][startCol].h = 0.0;
    cellDetails[startRow][startCol].parentRow = startRow;
    cellDetails[startRow][startCol].parentCol = startCol;

    openList.push_back(std::make_pair(0.0, std::make_pair(startRow, startCol)));

    bool destFound = false; 

    // Possible movements in 8 directions (Horizontal, Vertical, Diagonal) 
    int rowDir[] = {-1, 1, 0, 0, -1, -1, 1, 1}; 
    int colDir[] = {0, 0, -1, 1, -1, 1, -1, 1};

    while (!openList.empty()) {
        // Estrai il nodo con il costo 'f' minore
        auto it = std::min_element(openList.begin(), openList.end(), 
            [](const std::pair<double, std::pair<int, int>>& a, const std::pair<double, std::pair<int, int>>& b) {
                return a.first < b.first;
            });
            
        std::pair<double, std::pair<int, int>> p = *it;
        openList.erase(it);

        int r = p.second.first;
        int c = p.second.second;
        cellDetails[r][c].closed = true;

        for (int i = 0; i < 8; i++) {
            int newRow = r + rowDir[i];
            int newCol = c + colDir[i];

            // Check that coordinates are within limits 
            if (newRow >= 0 && newRow < 20 && newCol >= 0 && newCol < 20) {
                
                // If we have reached the destination 
                if (newRow == goalRow && newCol == goalCol) {
                    cellDetails[newRow][newCol].parentRow = r;
                    cellDetails[newRow][newCol].parentCol = c;
                    destFound = true;
                    break;
                }
				
                // Consider all cells DIFFERENT from 'O' (Obstacle/Unexplored) as walkable 
                if (!cellDetails[newRow][newCol].closed && m_cMapMatrix[newRow][newCol] != 'O') {
                    
                    // Costo movimento: 1.0 dritto, 1.414 diagonale
                    double gNew = cellDetails[r][c].g + ((i < 4) ? 1.0 : 1.414);
                    // Euristic: Distanza euclidea dal target
                    double hNew = sqrt(pow(newRow - goalRow, 2) + pow(newCol - goalCol, 2));
                    double fNew = gNew + hNew;
					
                    // Se è un percorso migliore o non è mai stato visitato
                    if (cellDetails[newRow][newCol].f > fNew) {
                        openList.push_back(std::make_pair(fNew, std::make_pair(newRow, newCol)));
                        cellDetails[newRow][newCol].g = gNew;
                        cellDetails[newRow][newCol].h = hNew;
                        cellDetails[newRow][newCol].f = fNew;
                        cellDetails[newRow][newCol].parentRow = r;
                        cellDetails[newRow][newCol].parentCol = c;
                    }
                }
            }
        }
        if (destFound) break;
    }

    // ---------------------------------------------------------
    // 5. RICOSTRUZIONE DEL PERCORSO
    // ---------------------------------------------------------
    
    if (destFound) {
        int currRow = goalRow;
        int currCol = goalCol;
        std::vector<std::pair<int, int>> reversePath;

        // Climb from the target towards the start via parents 
        while (!(cellDetails[currRow][currCol].parentRow == currRow && cellDetails[currRow][currCol].parentCol == currCol)) {
            reversePath.push_back(std::make_pair(currRow, currCol));
            int tempRow = cellDetails[currRow][currCol].parentRow;
            int tempCol = cellDetails[currRow][currCol].parentCol;
            currRow = tempRow;
            currCol = tempCol;
        } 
		
        // Converti gli indici della matrice di nuovo in coordinate metriche spaziali
        // Puntando esattamente al centro della cella (+ 0.075)
        for (int i = reversePath.size() - 1; i >= 0; i--) {
            dVector2 wp;
            wp.x = (reversePath[i].second * 0.15) - 1.5 + 0.075; 
            wp.y = (reversePath[i].first * 0.15) - 1.5 + 0.075;
            path.push_back(wp);
        }
    }

    return path;
}
void CSanitizerController::NavigateByMap(unsigned int un_priority)
{
    // 1. CONDIZIONE DI ATTIVAZIONE: Abbiamo trovato tutte le stanze?
    // And is the map stable (not in reset phase)? 
    if (m_nRegisteredRoomsCount < m_nRoomsNumber || m_nInconsistencyCounter >= INCONSISTENCY_THRESHOLD) {
        m_bPathfindingActive = false;
        m_fActivationTable[un_priority][2] = 0.0;
        return;
    }

    // 2. RESPECT FOR CLEANING FSM: If a room is already being cleaned, do not disturb 
    if (m_nSanitizeState > 0) {
        m_bPathfindingActive = false;
        m_fActivationTable[un_priority][2] = 0.0;
        return;
    }

    // 3. chrashes controll
    double* cont = m_seContact->GetSensorReading(m_pcEpuck);
    double maxC = 0.0;
    for (int i = 0; i < m_seContact->GetNumberOfInputs(); i++) if (cont[i] > maxC) maxC = cont[i];
    
    if (maxC > 0.5) { 
        ::printf("\n[A* ALARM] Wall Encountered, recalculating path.\n");
        m_bPathfindingActive = false; // Interrupts the current path 
        m_fActivationTable[un_priority][2] = 0.0; 
        return; 
    } 

    // 4. CALCOLO DEL PERCORSO: Se non abbiamo un percorso attivo, chiediamo ad A*
    if (!m_bPathfindingActive || m_currentPath.empty() || m_nCurrentPathIndex >= m_currentPath.size()) {
        m_currentPath = FindBestAStarPath();
        if (!m_currentPath.empty()) {
            m_nCurrentPathIndex = 0;
            m_bPathfindingActive = true;
            ::printf("\n[A*] Nuovo percorso calcolato con %zu waypoints!\n", m_currentPath.size());
        } else { 
            // Nessun percorso trovato (magari non ci sono stanze sporche)
            m_bPathfindingActive = false;
            m_fActivationTable[un_priority][2] = 0.0;
            return;
        }
    }

    // 5. NAVIGAZIONE VERSO I WAYPOINT
    if (m_bPathfindingActive) {
        dVector2 robotPos = m_pcEpuck->GetPosition();
        dVector2 nextWaypoint = m_currentPath[m_nCurrentPathIndex];

        // Calculate distance from current waypoint 
        double dist = sqrt(pow(robotPos.x - nextWaypoint.x, 2) + pow(robotPos.y - nextWaypoint.y, 2));

        if (dist < 0.08) { // If we are close enough (8 cm), move to the next waypoint 
            m_nCurrentPathIndex++;
            if (m_nCurrentPathIndex >= m_currentPath.size()) {
                m_bPathfindingActive = false; // Siamo arrivati a destinazione!
                m_fActivationTable[un_priority][2] = 0.0;
                return;
            }
            nextWaypoint = m_currentPath[m_nCurrentPathIndex]; // Aggiorna al nuovo waypoint
        }
		
        // Steering calculation to point straight to the waypoint 
        double dx = nextWaypoint.x - robotPos.x;
        double dy = nextWaypoint.y - robotPos.y;
        double angle = atan2(dy, dx) - m_pcEpuck->GetRotation();
        
        // Angle normalization between -PI and PI 
        while (angle > M_PI) angle -= 2 * M_PI; 
        while (angle < -M_PI) angle += 2 * M_PI;

        double fC1 = SPEED / M_PI;
        m_fActivationTable[un_priority][0] = SPEED * cos(angle / 2.0) - fC1 * angle;
        m_fActivationTable[un_priority][1] = SPEED * cos(angle / 2.0) + fC1 * angle;
		
        // 6. TAKING CONTROL AND SUPPRESSING THE REST 
        m_fActivationTable[un_priority][2] = 1.0;
        m_fActivationTable[un_priority][3] = 4.5; 

        // turn off all the behaviours
        m_fActivationTable[0][2] = 0.0; 
        m_fActivationTable[1][2] = 0.0; 
        m_fActivationTable[4][2] = 0.0;
        m_fActivationTable[5][2] = 0.0;

        // green led setting
        m_pcEpuck->SetAllColoredLeds(LED_COLOR_GREEN);
    }
}