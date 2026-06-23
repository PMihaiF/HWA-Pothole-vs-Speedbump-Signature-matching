#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <cmath>
#include <algorithm>
#include <iomanip> // Adăugat pentru setprecision

using namespace std;

// Parametri optimizati pentru Signature Matching 
#define WINDOW_SIZE 16          
#define COOLDOWN_SAMPLES 30     // ~1.5 secunde pauza dupa un eveniment
#define PRAG_ACTIVARE 4.0       // Prag ridicat pentru a ignora macadamul (reduce numarul total de evenimente)
#define FERESTRA_ANALIZA 6      // Cate esantioane capturam (300ms) pentru a vedea toata forma socului

// ---------------------------------------------------------
// FUNCȚIA CORE PENTRU FPGA (Top-Level Function pentru Vitis)
// ---------------------------------------------------------
int detectie_groapa(float acc_z) {
    #pragma HLS PIPELINE II=1
    
    static float fereastra[WINDOW_SIZE] = {0};
    static float suma = 0.0f;
    static int index = 0;
    static bool buffer_plin = false;
    
    static int cooldown = 0; 
    static int stare_analiza = 0; // 0 = Asteptare, 1 = Capturare unda soc
    static int esantioane_analizate = 0;
    static float max_pozitiv = 0.0f;
    static float max_negativ = 0.0f;

    // Moving Average O(1)
    suma -= fereastra[index];
    fereastra[index] = acc_z;
    suma += acc_z;
    index++;
    
    if (index >= WINDOW_SIZE) {
        index = 0;
        buffer_plin = true;
    }

    if (!buffer_plin) return 0;

    if (cooldown > 0) {
        cooldown--;
        return 0;
    }

    float media = suma / WINDOW_SIZE; 
    float diff = acc_z - media;

    // FSM: Signature Matching Logic
    if (stare_analiza == 0) {
        // Cautam un soc initial puternic (pozitiv sau negativ)
        if (std::abs(diff) > PRAG_ACTIVARE) {
            stare_analiza = 1;
            esantioane_analizate = 0;
            max_pozitiv = diff;
            max_negativ = diff;
        }
    } else {
        // Suntem in fereastra de "ascultare". Capturam varfurile undei de soc.
        if (diff > max_pozitiv) max_pozitiv = diff;
        if (diff < max_negativ) max_negativ = diff;
        
        esantioane_analizate++;
        
        // După 300ms, tragem concluzia
        if (esantioane_analizate >= FERESTRA_ANALIZA) {
            stare_analiza = 0;
            cooldown = COOLDOWN_SAMPLES;
            
            // Decizie bazata pe care soc a fost dominant
            if (max_pozitiv >= std::abs(max_negativ)) {
                return 1;  // Impactul in sus a fost mai violent -> Speedbump
            } else {
                return -1; // Caderea a fost mai violenta -> Pothole
            }
        }
    }

    return 0;
}

// Functie ajutatoare pentru a extrage timpul de pornire absolut din time.csv
double get_start_time(const string& filename) {
    ifstream file(filename);
    if (!file.is_open()) return 0.0;
    string line;
    bool first_line = true;
    while (getline(file, line)) {
        if (line.empty()) continue;
        if (first_line) {
            first_line = false;
            continue;
        }
        stringstream ss(line);
        string event_type, exp_time, sys_time;
        if (!getline(ss, event_type, ',')) continue;
        if (!getline(ss, exp_time, ',')) continue;
        if (!getline(ss, sys_time, ',')) continue;
        
        // Curatam ghilimelele reziduale din formatul CSV
        if (!event_type.empty() && event_type.front() == '"') event_type.erase(0, 1);
        if (!event_type.empty() && event_type.back() == '"') event_type.pop_back();
        if (!sys_time.empty() && sys_time.front() == '"') sys_time.erase(0, 1);
        if (!sys_time.empty() && sys_time.back() == '"') sys_time.pop_back();
        
        if (event_type == "START") {
            try {
                return stod(sys_time);
            } catch (...) {
                return 0.0;
            }
        }
    }
    return 0.0;
}

// ---------------------------------------------------------
// TESTBENCH / MEDIUL DE SIMULARE SOFTWARE
// ---------------------------------------------------------
int main() {
    // Citim offset-ul initial din time.csv
    double start_time = get_start_time("time.csv");

    ifstream file("Accelerometer.csv");
    string line;

    if (!file.is_open()) {
        cerr << "Eroare: Nu am putut deschide Accelerometer.csv!" << endl;
        return 1;
    }

    cout << "--- Incepere Simulare Signature Matching (HLS) ---" << endl;
    if (start_time > 0.0) {
        cout << "[+] S-a gasit time.csv. Offset-ul de timp Unix este: " << fixed << setprecision(3) << start_time << endl;
    }
    
    int numar_esantion = 0;
    int detectii_totale = 0;
    bool first_line = true;

    // Determinam rata reala de esantionare din primele doua randuri valide,
    // la fel ca in visualize_groapa.py, ca sa nu presupunem un /20 fix
    // (valabil doar daca inputul e mereu ~400Hz).
    const double TARGET_HZ = 20.0;
    int decim_step = 1;
    bool rate_computed = false;
    bool have_prev_timp = false;
    double prev_timp_raw = 0.0;

    while (getline(file, line)) {
        if (line.empty()) continue;
        stringstream ss(line);
        string item;
        double timp; // Schimbat in double pentru a suporta timestamp-uri lungi fara pierdere de precizie
        float ax, ay, az;

        if (first_line) {
            first_line = false;
            if (line.find("Time") != string::npos || line.find("timp") != string::npos) continue;
        }

        try {
            getline(ss, item, ','); timp = stod(item) + start_time;
            getline(ss, item, ','); ax = stof(item);
            getline(ss, item, ','); ay = stof(item);
            getline(ss, item, ','); az = stof(item);
        } catch (...) { continue; }

        numar_esantion++;

        if (!rate_computed) {
            if (!have_prev_timp) {
                prev_timp_raw = timp;
                have_prev_timp = true;
            } else {
                double dt = timp - prev_timp_raw;
                if (dt > 0.0) {
                    double hz = 1.0 / dt;
                    if (hz > TARGET_HZ * 1.5) {
                        decim_step = max(1, static_cast<int>(round(hz / TARGET_HZ)));
                    }
                    cout << "[!] Info: Rata de esantionare detectata: " << fixed << setprecision(1)
                         << hz << "Hz -> decimare la pas " << decim_step << " (~"
                         << (hz / decim_step) << "Hz)" << endl;
                }
                rate_computed = true;
            }
        }

        if (numar_esantion % decim_step != 0) continue;
        
        int rezultat = detectie_groapa(az);
        
        if (rezultat != 0) {
            detectii_totale++;
            string tip = (rezultat > 0) ? "SPEEDBUMP" : "POTHOLE";
            cout << "[!] " << tip << " detectat (Esantion: " << numar_esantion << " | Timp: " << fixed << setprecision(3) << timp << "s)" << endl;
        }
    }

    file.close();
    cout << "--- Simulare Incheiata ---" << endl;
    cout << "Anomalii detectate: " << detectii_totale << endl;
    
    return 0;
}