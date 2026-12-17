// Host test: car_sensors.hpp (Build #3 log-only driving-status plumbing)
#include <stdio.h>
#include <string.h>
#include "car_sensors.hpp"

static int checks = 0, fails = 0;
#define CHECK(c) do { ++checks; if (!(c)) { ++fails; printf("FAIL %d: %s\n", __LINE__, #c); } } while (0)

int main() {
    using namespace carsens;
    Reading r = parse("");
    CHECK(r.state == kUnknown && r.gear == 0 && r.speedMm == -1);
    r = parse(0);
    CHECK(r.state == kUnknown);
    r = parse("g 100 P\ns 100 0\n");
    CHECK(r.gear == 'P' && r.speedMm == 0 && r.state == kParked);
    r = parse("g 100 D\ns 100 8000\n");
    CHECK(r.gear == 'D' && r.speedMm == 8000 && r.state == kMoving);
    r = parse("g 100 N\ns 100 0\n");
    CHECK(r.state == kParked);
    r = parse("g 100 R\ns 100 300\n");
    CHECK(r.state == kUnknown);  // creeping reverse: no guess
    r = parse("g 100 ?\ns 100 0\n");
    CHECK(r.state == kUnknown);  // manual gearbox: gear unavailable
    r = parse("p 50\ng 60 D\ns 70 1000\ns 80 0\ng 90 P\n");
    CHECK(r.gear == 'P' && r.speedMm == 0 && r.state == kParked);  // last wins
    r = parse("garbage\nx 1 2\ng\ns\n");
    CHECK(r.state == kUnknown && r.speedMm == -1);
    r = parse("s 100 501\n");
    CHECK(r.state == kMoving);
    r = parse("s 100 500\n");
    CHECK(r.state == kUnknown);
    CHECK(!strcmp(stateName(kParked), "parked"));
    CHECK(!strcmp(stateName(kMoving), "moving"));
    CHECK(!strcmp(stateName(kUnknown), "unknown"));
    printf("car_sensors: %d/%d checks passed\n", checks - fails, checks);
    return fails ? 1 : 0;
}
