#include <iostream>
#include <vector>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <string>
#include <algorithm>
#include <memory>
#include <cstdio>

const double PLANE_WEIGHT        = 98000.0;
const double WING_SIZE           = 201.0;
const double ENGINE_POWER        = 3 * 93100.0;
const double LIFT_BASE           = 0.2;
const double THROTTLE_MAX        = 1.1;
const double START_HEIGHT        = 500.0;
const double TARGET_HEIGHT       = 8000.0;
const double START_SPEED         = 330.0 / 3.6;
const double TARGET_SPEED        = 900.0 / 3.6;
const double G_CONST             = 9.81;
const double MATH_PI             = 3.14159;
const double MAX_PITCH           = 15.0;
const double RAD_CONV            = 57.3;
const double MAX_V_SPEED         = 8.0;
const double MIN_V               = START_SPEED;
const double STEP_H              = 250;

class FileSaver {
private:
    std::ofstream fout;

public:
    FileSaver(const std::string& fname) {
        fout.open(fname);
        if (!fout.is_open()) {
            throw std::runtime_error("File error: " + fname);
        }
    }

    ~FileSaver() {
        if (fout.is_open()) fout.close();
    }

    void add_line(const std::vector<double>& data_line) {
        for (size_t idx = 0; idx < data_line.size(); ++idx) {
            fout << std::setprecision(6) << data_line[idx];
            if (idx < data_line.size() - 1) fout << ",";
        }
        fout << "\n";
    }

    void add_titles(const std::vector<std::string>& titles) {
        for (size_t idx = 0; idx < titles.size(); ++idx) {
            fout << titles[idx];
            if (idx < titles.size() - 1) fout << ",";
        }
        fout << "\n";
    }
};

class Atmosphere {
private:
    std::vector<double> h_list;
    std::vector<double> temp_list;
    std::vector<double> press_list;
    std::vector<double> dens_list;
    std::vector<double> sound_list;

    void fill_data() {
        h_list     = {0, 500, 1000, 2000, 3000, 4000, 5000, 6000, 7000, 8000, 9000, 10000};
        temp_list  = {288.15, 284.9, 281.651, 275.154, 268.659, 262.166, 255.676,
                      249.187, 242.7, 236.215, 229.733, 223.252};
        press_list = {1.01325e5, 9.54613e4, 8.98763e4, 7.95014e4, 7.01212e4, 6.16604e4,
                      5.40483e4, 4.72176e4, 4.11051e4, 3.56516e4, 3.08007e4, 2.64999e4};
        dens_list  = {1.22500, 1.16727, 1.11166, 1.00655, 0.909254, 0.819347, 0.736429,
                      0.660111, 0.590018, 0.526783, 0.467063, 0.413510};
        sound_list = {340.294, 338.37, 336.435, 332.532, 328.584, 324.589, 320.545,
                      316.452, 312.306, 308.105, 303.848, 299.532};
    }

public:
    Atmosphere() {
        fill_data();
    }

    double get_val(double h_now, const std::vector<double>& h_vec, const std::vector<double>& val_vec) const {
        if (h_now <= h_vec[0]) return val_vec[0];
        if (h_now >= h_vec.back()) return val_vec.back();

        for (size_t i = 0; i < h_vec.size() - 1; i++) {
            if (h_now >= h_vec[i] && h_now <= h_vec[i + 1]) {
                double frac = (h_now - h_vec[i]) / (h_vec[i + 1] - h_vec[i]);
                return val_vec[i] + frac * (val_vec[i + 1] - val_vec[i]);
            }
        }
        return 0.1;
    }

    double get_temp(double h) const { return get_val(h, h_list, temp_list); }
    double get_press(double h) const { return get_val(h, h_list, press_list); }
    double get_dens(double h) const { return get_val(h, h_list, dens_list); }
    double get_sound(double h) const { return get_val(h, h_list, sound_list); }
    double get_mach(double v, double h) const { return v / get_sound(h); }
};

class StepData {
public:
    double t;
    double h;
    double v;

    StepData(double tt = 0, double hh = 0, double vv = 0)
        : t(tt), h(hh), v(vv) {}

    void show() const {
        std::cout << std::fixed << std::setprecision(3);
        std::cout << "t=" << t << " H=" << h << " V=" << v * 3.6;
    }
};

class FlightPath {
private:
    std::vector<StepData> path_points;

public:
    FlightPath() {}

    void add_step(const StepData& pt) {
        path_points.push_back(pt);
    }

    const std::vector<StepData>& get_steps() const {
        return path_points;
    }

    double total_time() const {
        return path_points.empty() ? 0 : path_points.back().t;
    }

    void store_file(const std::string& fname) {
        FileSaver writer(fname);
        writer.add_titles({"time_s", "altitude_m", "velocity_ms"});

        for (const auto& pt : path_points) {
            std::vector<double> row = {pt.t, pt.h, pt.v};
            writer.add_line(row);
        }
    }

    void draw_charts() const {
        FILE* gp = _popen("\"C:\\gnuplot\\bin\\gnuplot.exe\" -persist", "w");
        if (!gp) {
            std::cerr << "Gnuplot not found" << std::endl;
            return;
        }

        fprintf(gp, "set terminal wxt size 1200,800 font 'Arial,12'\n");
        fprintf(gp, "set multiplot layout 2,2 title 'Flight Data'\n");

        fprintf(gp, "set title 'Height vs Time'\n");
        fprintf(gp, "set xlabel 'Time, s'\n");
        fprintf(gp, "set ylabel 'Height, m'\n");
        fprintf(gp, "set grid\n");
        fprintf(gp, "set yrange[0:9000]\n");
        fprintf(gp, "plot '-' with lines lw 2 lc 'blue' title 'Height'\n");
        for (const auto& pt : path_points) {
            fprintf(gp, "%f %f\n", pt.t, pt.h);
        }
        fprintf(gp, "e\n");

        fprintf(gp, "set title 'Speed vs Time'\n");
        fprintf(gp, "set xlabel 'Time, s'\n");
        fprintf(gp, "set ylabel 'Speed, km/h'\n");
        fprintf(gp, "set grid\n");
        fprintf(gp, "set yrange[0:1100]\n");
        fprintf(gp, "plot '-' with lines lw 2 lc 'red' title 'Speed'\n");
        for (const auto& pt : path_points) {
            fprintf(gp, "%f %f\n", pt.t, pt.v * 3.6);
        }
        fprintf(gp, "e\n");

        fprintf(gp, "unset multiplot\n");
        fflush(gp);
        std::cin.get();
        _pclose(gp);
    }
};

class Plane {
private:
    double wing_square;
    double start_weight;
    Atmosphere atm;

public:
    double weight;
    double thrust_val;
    double fuel_rate;
    double drag0;
    double ind_factor;
    double max_cl;

    Plane(double w = PLANE_WEIGHT, double wing = WING_SIZE)
        : wing_square(wing), start_weight(w), atm(), weight(w) {

        thrust_val = ENGINE_POWER * THROTTLE_MAX;
        fuel_rate  = 1.4;
        drag0      = 0.0275;
        ind_factor = 0.05;
        max_cl     = 1.1;
    }

    double find_aoa(double h_cur, double v_cur) {
        double rho = atm.get_dens(h_cur);
        double dcy = cl_slope();
        double q   = 0.5 * rho * v_cur * v_cur;
        double p   = real_thrust(h_cur);

        double aoa = (PLANE_WEIGHT * G_CONST - q * WING_SIZE * LIFT_BASE) / (q * WING_SIZE * dcy + p);
        return aoa;
    }

    double cl_slope() const {
        double span = 37.55;
        double ar   = span * span / WING_SIZE;
        return ((2 * MATH_PI * ar) / (2 + pow(4 + ar * ar, 0.5))) * MATH_PI / 180;
    }

    double get_cl(double aoa) const {
        if (aoa < 0) aoa = 0;
        if (aoa > 12) aoa = 12;
        double dcy = cl_slope();
        double cl  = 0.25 + dcy * aoa;
        if (cl > 1.1) return 1.1;
        return cl;
    }

    double get_cd(double cl_val) const {
        return drag0 + ind_factor * cl_val * cl_val;
    }

    double lift_force(double v_cur, double h_cur, double aoa) const {
        double rho = atm.get_dens(h_cur);
        double cl  = get_cl(aoa);
        double L   = 0.5 * rho * v_cur * v_cur * WING_SIZE * cl;
        return L;
    }

    double drag_force(double v_cur, double h_cur, double aoa) const {
        double rho = atm.get_dens(h_cur);
        double cd  = get_cd(get_cl(aoa));
        double D   = 0.5 * rho * v_cur * v_cur * WING_SIZE * cd;
        return D;
    }

    double real_thrust(double h_cur) {
        double p0 = atm.get_press(0);
        double p1 = atm.get_press(h_cur);
        return ENGINE_POWER * THROTTLE_MAX * pow(p1 / p0, 0.7);
    }
};

class Solver {
private:
    Atmosphere atm;

public:
    Solver() {}

    double time_accel(double h, double v1, double v2, Plane& pl) {
        double v_avg = (v1 + v2) / 2;
        if (v_avg < MIN_V) v_avg = MIN_V;
        double p_cur = pl.real_thrust(h);
        double aoa   = pl.find_aoa(h, v_avg);

        double cd    = pl.get_cd(pl.get_cl(aoa));
        double rho   = atm.get_dens(h);
        double q     = 0.5 * v_avg * v_avg * rho;
        double a_rad = aoa / RAD_CONV;
        double acc_x = ((p_cur * cos(a_rad)) - q * cd * WING_SIZE) / PLANE_WEIGHT;
        return (v2 - v1) / acc_x;
    }

    double time_climb(double h1, double h2, double v, Plane& pl) {
        double h_avg = (h2 - h1) / 2;
        double p_cur = pl.real_thrust(h_avg);
        double aoa   = pl.find_aoa(h_avg, v);

        double cd    = pl.get_cd(pl.get_cl(aoa));
        double rho   = atm.get_dens(h_avg);
        double q     = 0.5 * v * v * rho;
        double D     = q * WING_SIZE * cd;

        double sin_theta = std::min((p_cur - D) / (PLANE_WEIGHT * G_CONST), MAX_PITCH / RAD_CONV);
        double vy        = v * sin_theta;
        if (vy > MAX_V_SPEED) vy = MAX_V_SPEED;

        double dt = (h2 - h1) / vy;
        return dt;
    }

    double time_climb_accel(double h1, double h2, double v1, double v2, Plane& pl) {
        double h_avg = 0.5 * (h2 - h1);
        double v_avg = 0.5 * (v2 - v1);

        double dh = h2 - h1;
        double dv = v2 - v1;

        double t_climb = time_climb(h1, h2, v_avg, pl);
        double t_acc   = time_accel(h_avg, v1, v2, pl);

        double dt = std::max(t_climb, t_acc);

        double vy = dh / dt;
        if (vy > MAX_V_SPEED) {
            double dt_alt = dh / MAX_V_SPEED;
            dt = dt_alt;
        }
        return dt;
    }

    FlightPath find_best_path(Plane& pl) {
        int n_steps = (TARGET_HEIGHT - START_HEIGHT) / STEP_H;
        double step_v = (TARGET_SPEED - START_SPEED) / n_steps;

        std::vector<double> h_vec(n_steps + 1);
        std::vector<double> v_vec(n_steps + 1);

        for (int i = 0; i <= n_steps; i++) {
            h_vec[i] = START_HEIGHT + i * STEP_H;
            v_vec[i] = START_SPEED + i * step_v;
        }

        std::cout << "Time minimization\n";
        std::cout << "Steps: " << n_steps << "\n";

        std::vector<std::vector<double>> cost(n_steps + 1, std::vector<double>(n_steps + 1, 1e9));
        std::vector<std::vector<double>> time_val(n_steps + 1, std::vector<double>(n_steps + 1, 0.0));
        std::vector<std::vector<int>> prev_h(n_steps + 1, std::vector<int>(n_steps + 1, -1));
        std::vector<std::vector<int>> prev_v(n_steps + 1, std::vector<int>(n_steps + 1, -1));

        cost[0][0] = 0.0;

        for (int i = 0; i <= n_steps; i++) {
            for (int j = 0; j <= n_steps; j++) {
                if (cost[i][j] >= 1e9) continue;
                double h_now = h_vec[i];
                double v_now = v_vec[j];

                if (j < n_steps) {
                    double v_next = v_vec[j + 1];
                    double t_acc  = time_accel(h_now, v_now, v_next, pl);
                    double new_cost = cost[i][j] + t_acc;

                    if (new_cost < cost[i][j + 1]) {
                        cost[i][j + 1] = new_cost;
                        time_val[i][j + 1] = time_val[i][j] + t_acc;
                        prev_h[i][j + 1] = i;
                        prev_v[i][j + 1] = j;
                    }
                }

                if (i < n_steps) {
                    double h_next = h_vec[i + 1];
                    double t_up   = time_climb(h_now, h_next, v_now, pl);
                    double new_cost = cost[i][j] + t_up;

                    if (new_cost < cost[i + 1][j]) {
                        cost[i + 1][j] = new_cost;
                        time_val[i + 1][j] = time_val[i][j] + t_up;
                        prev_h[i + 1][j] = i;
                        prev_v[i + 1][j] = j;
                    }
                }

                if (i < n_steps && j < n_steps) {
                    double h_next = h_vec[i + 1];
                    double v_next = v_vec[j + 1];
                    double t_both = time_climb_accel(h_now, h_next, v_now, v_next, pl);
                    double new_cost = cost[i][j] + t_both;

                    if (new_cost < cost[i + 1][j + 1]) {
                        cost[i + 1][j + 1] = new_cost;
                        time_val[i + 1][j + 1] = time_val[i][j] + t_both;
                        prev_h[i + 1][j + 1] = i;
                        prev_v[i + 1][j + 1] = j;
                    }
                }
            }
        }

        std::cout << "Time matrix (s):\n";
        std::cout << "     V";
        for (int j = 0; j <= n_steps; j++) {
            std::cout << std::setw(7) << (int)v_vec[j];
        }
        std::cout << "\nH\n";
        for (int i = 0; i <= n_steps; i++) {
            std::cout << std::setw(5) << (int)h_vec[i];
            for (int j = 0; j <= n_steps; j++) {
                if (time_val[i][j] < 1e8) {
                    std::cout << std::setw(7) << (int)time_val[i][j];
                } else {
                    std::cout << std::setw(7) << "---";
                }
            }
            std::cout << "\n";
        }

        FlightPath path;
        StepData pt;
        std::vector<std::pair<double, double>> track;

        int cur_h = n_steps, cur_v = n_steps;
        int idx = 0;

        while (cur_h >= 0 && cur_v >= 0) {
            track.push_back(std::make_pair(h_vec[cur_h], v_vec[cur_v]));
            pt.t = time_val[cur_h][cur_v];
            pt.h = h_vec[cur_h];
            pt.v = v_vec[cur_v];
            path.add_step(pt);

            int ph = prev_h[cur_h][cur_v];
            int pv = prev_v[cur_h][cur_v];
            if (ph == -1) break;
            cur_h = ph;
            cur_v = pv;

            std::cout << "Best path point\n";
            std::cout << "Height: " << track[idx].first << "\nSpeed: " << track[idx].second << "\n\n";
            std::cout << "Current step\n";
            std::cout << "Time: " << pt.t << " H: " << pt.h << " V:" << pt.v << "\n";
            idx++;
        }

        return path;
    }
};

int main() {
    try {
        Plane aircraft;
        Solver engine;
        FlightPath result = engine.find_best_path(aircraft);
        result.store_file("flight_path.csv");
        result.draw_charts();
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << std::endl;
        return 1;
    }
    return 0;
}