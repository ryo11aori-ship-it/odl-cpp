#include <bits/stdc++.h>
using namespace std;

// Core types and functions ported from Go ODL

struct Cell {
    int R, I;
    bool operator==(const Cell& other) const { return R == other.R && I == other.I; }
    bool operator!=(const Cell& other) const { return !(*this == other); }
};

pair<double, double> XY(const Cell& c) {
    if (c.R == 0) return {0, 0};
    double ang = 2.0 * M_PI * c.I / (8.0 * c.R);
    return {c.R * cos(ang), c.R * sin(ang)};
}

double Dist(const Cell& c1, const Cell& c2) {
    auto [x1, y1] = XY(c1);
    auto [x2, y2] = XY(c2);
    return sqrt((x1-x2)*(x1-x2) + (y1-y2)*(y1-y2));
}

vector<Cell> Neighbors(const Cell& c, int maxR) {
    vector<Cell> res;
    for (int r = c.R - 1; r <= c.R + 1; ++r) {
        if (r < 0 || r > maxR) continue;
        if (r == 0) {
            if (c.R <= 1) {
                Cell nc{0, 0};
                if (nc != c && Dist(c, nc) < 1.5) res.push_back(nc);
            }
            continue;
        }
        int maxI = 8 * r;
        if (c.R == 0) {
            for (int i = 0; i < maxI; ++i) {
                Cell nc{r, i};
                if (nc != c && Dist(c, nc) < 1.5) res.push_back(nc);
            }
        } else {
            int centerI = round(c.I * r / (double)c.R);
            for (int di = -8; di <= 8; ++di) {
                int i = (centerI + di) % maxI;
                if (i < 0) i += maxI;
                Cell nc{r, i};
                if (nc != c && Dist(c, nc) < 1.5) {
                    bool isDup = false;
                    for (const auto& ex : res) if (ex == nc) { isDup = true; break; }
                    if (!isDup) res.push_back(nc);
                }
            }
        }
    }
    return res;
}

pair<double, double> GetDir(const string& state) {
    if (state.size() == 2) {
        char d = state[1];
        if (d == 'U') return {0, 1};
        if (d == 'D') return {0, -1};
        if (d == 'L') return {-1, 0};
        if (d == 'R') return {1, 0};
    }
    return {0, 0};
}

string Field(const Cell& c, const map<Cell, string>& infra, const string& s, int maxR) {
    auto [cx, cy] = XY(c);
    auto [dx, dy] = GetDir(s);
    double px = 0, py = 0;
    bool found = false;
    for (int r = c.R - 2; r <= c.R + 2; ++r) {
        if (r < 0 || r > maxR) continue;
        if (r == 0) {
            Cell nc{0, 0};
            if (infra.count(nc) && infra.at(nc) == "P") {
                auto [nx, ny] = XY(nc);
                double vx = nx - cx, vy = ny - cy;
                if (vx * dx + vy * dy >= -0.1) {
                    double d = sqrt(vx*vx + vy*vy);
                    if (d > 0 && d < 2.5) { px += vx / d; py += vy / d; found = true; }
                }
            }
            continue;
        }
        int maxI = 8 * r;
        if (c.R == 0) {
            for (int i = 0; i < maxI; ++i) {
                Cell nc{r, i};
                if (infra.count(nc) && infra.at(nc) == "P") {
                    auto [nx, ny] = XY(nc);
                    double vx = nx - cx, vy = ny - cy;
                    if (vx * dx + vy * dy >= -0.1) {
                        double d = sqrt(vx*vx + vy*vy);
                        if (d > 0 && d < 2.5) { px += vx / d; py += vy / d; found = true; }
                    }
                }
            }
        } else {
            int centerI = round(c.I * r / (double)c.R);
            for (int di = -12; di <= 12; ++di) {
                int i = (centerI + di) % maxI;
                if (i < 0) i += maxI;
                Cell nc{r, i};
                if (infra.count(nc) && infra.at(nc) == "P") {
                    auto [nx, ny] = XY(nc);
                    double vx = nx - cx, vy = ny - cy;
                    if (vx * dx + vy * dy >= -0.1) {
                        double d = sqrt(vx*vx + vy*vy);
                        if (d > 0 && d < 2.5) { px += vx / d; py += vy / d; found = true; }
                    }
                }
            }
        }
    }
    if (!found) return s;
    string base = s.substr(0,1);
    vector<string> dirs = {base+"U", base+"D", base+"L", base+"R"};
    vector<double> dxs = {0, 0, -1, 1};
    vector<double> dys = {1, -1, 0, 0};
    double md = -999.0;
    string best = s;
    for (int j = 0; j < 4; ++j) {
        double dot = px * dxs[j] + py * dys[j];
        if (dot > md) { md = dot; best = dirs[j]; }
    }
    return best;
}

string Resolve(const vector<string>& states) {
    if (states.empty()) return "";
    bool hasR = false, hasB = false, hasY = false, hasP = false, hasCarrier = false;
    string dir;
    for (const auto& s : states) {
        if (s == "R") hasR = true;
        if (s == "B") hasB = true;
        if (s == "Y") hasY = true;
        if (s == "P") hasP = true;
        if (s.size() == 2) {
            hasCarrier = true;
            dir = string(1, s[1]);
            if (s[0] == 'R') hasR = true;
            if (s[0] == 'B') hasB = true;
        }
    }
    if (hasP) return "P";
    if (hasR && hasB && !hasY) return "Y";
    if (hasR && hasB && hasY) {
        if (hasCarrier) return "R" + dir;
        return "R";
    }
    if (hasR && hasY) {
        if (hasCarrier) return "B" + dir;
        return "B";
    }
    if (hasB && hasY) {
        if (hasCarrier) return "R" + dir;
        return "R";
    }
    if (hasY && hasCarrier) return "G" + dir;
    if (hasY) return "Y";
    for (const auto& s : states) if (s == "O") return "O";
    for (const auto& s : states) if (s == "M") return "M";
    for (const auto& s : states) if (s == "L") return "L";
    for (const auto& s : states) if (s == "H") return "H";
    for (const auto& s : states) if (s == "F") return "F";
    for (const auto& s : states) if (s == "N") return "N";
    for (const auto& s : states) if (s == "X") return "X";
    if (hasCarrier) {
        if (hasR) return "R" + dir;
        if (hasB) return "B" + dir;
        return "G" + dir;
    }
    if (hasR) return "R";
    if (hasB) return "B";
    for (const auto& s : states) if (s == "C") return "C";
    for (const auto& s : states) if (s == "K") return "K";
    for (const auto& s : states) if (s == "Br") return "Br";
    return states[0];
}

string binToStr(const string& bin) {
    string res;
    for (size_t i = 0; i < bin.size(); i += 8) {
        size_t end = min(i + 8, bin.size());
        string sub = bin.substr(i, end - i);
        long long val = stoll(sub, nullptr, 2);
        res += char(val);
    }
    return res;
}

void runODL(const string& data) {
    map<Cell, string> grid, infra;
    int maxR = 0;
    stringstream ss(data);
    string line;
    while (getline(ss, line)) {
        line = line.substr(0, line.find('#'));
        line.erase(0, line.find_first_not_of(" \t"));
        line.erase(line.find_last_not_of(" \t") + 1);
        if (line.empty()) continue;
        if (line.find("META_RADIUS:") == 0) {
            maxR = stoi(line.substr(12));
            continue;
        }
        if (line[0] == 'R') {
            size_t colon = line.find(':');
            if (colon == string::npos) continue;
            string coord = line.substr(1, colon - 1);
            size_t comma = coord.find(',');
            if (comma == string::npos) continue;
            int r = stoi(coord.substr(0, comma));
            int i = stoi(coord.substr(comma + 1));
            if (r > maxR) maxR = r;
            string s = line.substr(colon + 1);
            s.erase(0, s.find_first_not_of(" \t"));
            grid[{r, i}] = s;
            if (s == "P" || s == "C" || s == "K" || s == "R" || s == "B" || s == "Y" || s == "O" || s == "Br" || s == "M" || s == "L" || s == "H" || s == "F" || s == "N" || s == "X") {
                infra[{r, i}] = s;
            }
        }
    }
    string outBuf, bufF, bufN, bufX;
    int step = 1;
    while (true) {
        map<Cell, vector<string>> nextBuf;
        for (const auto& [c, s] : grid) {
            if (s.size() == 2) {
                auto [dx, dy] = GetDir(s);
                if (dx != 0 || dy != 0) {
                    Cell best; double maxDot = -999.0;
                    auto [cx, cy] = XY(c);
                    for (const auto& n : Neighbors(c, maxR + 1)) {
                        if (infra.count(n) && (infra.at(n) == "P" || infra.at(n) == "K" || infra.at(n) == "C" || infra.at(n) == "O" || infra.at(n) == "Br")) continue;
                        auto [nx, ny] = XY(n);
                        double vx = nx - cx, vy = ny - cy;
                        double norm = sqrt(vx*vx + vy*vy);
                        if (norm > 0) { vx /= norm; vy /= norm; }
                        double dot = vx * dx + vy * dy;
                        if (dot > maxDot) { maxDot = dot; best = n; }
                    }
                    if (maxDot > -999.0) nextBuf[best].push_back(s);
                    else nextBuf[c].push_back(s);
                }
            }
        }
        for (const auto& [c, s] : infra) nextBuf[c].push_back(s);
        for (auto& [c, states] : nextBuf) {
            for (auto& st : states) if (st.size() == 2) st = Field(c, infra, st, maxR + 1);
        }
        bool halt = false;
        for (const auto& [c, states] : nextBuf) {
            string infraType = infra.count(c) ? infra.at(c) : "";
            if (infraType == "M") {
                for (const auto& s : states) if (s.size() == 2) {
                    if (s[0] == 'R') outBuf += "1";
                    else if (s[0] == 'B') outBuf += "0";
                    else if (s[0] == 'G') {
                        if (!outBuf.empty()) {
                            long long val = stoll(outBuf, nullptr, 2);
                            cout << "SYSTEM OUTPUT: " << char(val) << endl;
                            outBuf.clear();
                        }
                    }
                }
                nextBuf[c] = {"M"};
            } else if (infraType == "F") {
                for (const auto& s : states) if (s.size() == 2) {
                    if (s[0] == 'R') bufF += "1";
                    else if (s[0] == 'B') bufF += "0";
                    else if (s[0] == 'G') {
                        if (!bufF.empty()) {
                            string str = binToStr(bufF);
                            cout << "SYSTEM FILE WRITE: " << str << endl;
                            ofstream f("odl_output.txt", ios::app);
                            if (f) f << str << endl;
                            bufF.clear();
                        }
                    }
                }
                nextBuf[c] = {"F"};
            } else if (infraType == "N") {
                for (const auto& s : states) if (s.size() == 2) {
                    if (s[0] == 'R') bufN += "1";
                    else if (s[0] == 'B') bufN += "0";
                    else if (s[0] == 'G') {
                        if (!bufN.empty()) {
                            string str = binToStr(bufN);
                            cout << "SYSTEM NETWORK GET: " << str << endl;
                            // http.Get omitted (no net in pure C++)
                            bufN.clear();
                        }
                    }
                }
                nextBuf[c] = {"N"};
            } else if (infraType == "X") {
                for (const auto& s : states) if (s.size() == 2) {
                    if (s[0] == 'R') bufX += "1";
                    else if (s[0] == 'B') bufX += "0";
                    else if (s[0] == 'G') {
                        if (!bufX.empty()) {
                            string str = binToStr(bufX);
                            cout << "SYSTEM EXECUTE: " << str << endl;
                            // exec omitted for safety
                            bufX.clear();
                        }
                    }
                }
                nextBuf[c] = {"X"};
            } else if (infraType == "H") {
                for (const auto& s : states) if (s.size() == 2) halt = true;
                nextBuf[c] = {"H"};
            }
        }
        grid.clear();
        for (const auto& [c, states] : nextBuf) grid[c] = Resolve(states);
        if (step % 4 == 0) {
            for (const auto& [c, s] : infra) {
                if (s == "C") {
                    Cell bestN; double maxY = -999.0; bool found = false;
                    for (const auto& n : Neighbors(c, maxR + 1)) {
                        if (!infra.count(n) || infra.at(n) == "R" || infra.at(n) == "B" || infra.at(n) == "Y") {
                            auto [_, ny] = XY(n);
                            if (ny > maxY) { maxY = ny; bestN = n; found = true; }
                        }
                    }
                    if (found) {
                        if (infra.count(bestN) && infra.at(bestN) == "R") grid[bestN] = "RU";
                        else if (infra.count(bestN) && infra.at(bestN) == "B") grid[bestN] = "BU";
                        else grid[bestN] = "GU";
                    }
                }
            }
        }
        if (halt) {
            cout << "PROGRAM HALTED." << endl;
            break;
        }
        step++;
    }
}

int main(int argc, char** argv) {
    string magic = "!!!ODL_PACKER_BOUNDARY!!!";
    // Self-extract omitted for simplicity (would read own exe)
    if (argc > 1) {
        ifstream f(argv[1]);
        string data((istreambuf_iterator<char>(f)), istreambuf_iterator<char>());
        runODL(data);
    } else {
        cout << "ODL C++ port (console mode). Provide .odl file or embed source." << endl;
        // Example run
        string example = "META_RADIUS: 6\nR1,0: RU\nR3,6: M\nR5,0: H";
        runODL(example);
    }
    return 0;
}
