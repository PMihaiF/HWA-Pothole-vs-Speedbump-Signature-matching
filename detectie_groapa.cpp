#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <cmath>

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

// ---------------------------------------------------------
// TESTBENCH / MEDIUL DE SIMULARE SOFTWARE
// ---------------------------------------------------------
int main() {
    ifstream file("Raw Data.csv");
    string line;

    if (!file.is_open()) {
        cerr << "Eroare: Nu am putut deschide Raw Data.csv!" << endl;
        return 1;
    }

    cout << "--- Incepere Simulare Signature Matching (HLS) ---" << endl;
    int numar_esantion = 0;
    int detectii_totale = 0;
    bool first_line = true;

    while (getline(file, line)) {
        if (line.empty()) continue;
        stringstream ss(line);
        string item;
        float timp, ax, ay, az, abs_acc;

        if (first_line) {
            first_line = false;
            if (line.find("Time") != string::npos || line.find("timp") != string::npos) continue;
        }

        try {
            getline(ss, item, ','); timp = stof(item);
            getline(ss, item, ','); ax = stof(item);
            getline(ss, item, ','); ay = stof(item);
            getline(ss, item, ','); az = stof(item);
            getline(ss, item, ','); abs_acc = stof(item);
        } catch (...) { continue; }

        numar_esantion++;
        if (numar_esantion % 20 != 0) continue; 
        
        int rezultat = detectie_groapa(az);
        
        if (rezultat != 0) {
            detectii_totale++;
            string tip = (rezultat > 0) ? "SPEEDBUMP" : "POTHOLE";
            cout << "[!] " << tip << " detectat (Esantion: " << numar_esantion << " | Timp: " << timp << "s)" << endl;
        }
    }

    file.close();
    cout << "--- Simulare Incheiata ---" << endl;
    cout << "Anomalii detectate: " << detectii_totale << endl;
    
    return 0;
}