#include <tsre/tests/PlacementOffsetTestSuite.h>

#include <tsre/tests/TokenTestSupport.h>
#include <tsre/Game.h>
#include <tsre/math3d/GLMatrix.h>
#include <tsre/tdb/TDB.h>
#include <tsre/tdb/TSection.h>
#include <tsre/tdb/TSectionDAT.h>
#include <tsre/world/Route.h>
#include <tsre/world/Tile.h>
#include <tsre/world/objects/WorldObj.h>
#include <cmath>

namespace {
bool near(float a, float b, float eps = 0.0001f) {
    return std::fabs(a - b) <= eps;
}

void apply(const float *translation, const float *rotationDeg, float *p, float *q) {
    Route::applyPlacementOffset(translation, rotationDeg, p, q);
}

class DragRoute : public Route {
public:
    Tile *testTile = NULL;

    Tile *requestTile(int, int, bool = true) override {
        return testTile;
    }

    void setDatabases(TDB *db) {
        trackDB = db;
        roadDB = db;
    }
};

void copy3(float *dst, const float *src) {
    dst[0] = src[0];
    dst[1] = src[1];
    dst[2] = src[2];
}

void copy4(float *dst, const float *src) {
    dst[0] = src[0];
    dst[1] = src[1];
    dst[2] = src[2];
    dst[3] = src[3];
}

bool same3(const float *a, const float *b) {
    return near(a[0], b[0]) && near(a[1], b[1]) && near(a[2], b[2]);
}

bool same4(const float *a, const float *b) {
    return near(a[0], b[0]) && near(a[1], b[1]) && near(a[2], b[2]) && near(a[3], b[3]);
}
}

int TsreTests::runPlacementOffsetSuite(bool verbose) {
    TokenTest::Suite test{"[tests:placement-offset]", verbose};
    const float zero3[3] = {0, 0, 0};

    {
        float p[3] = {10, 20, 30};
        float q[4] = {0, 0, 0, 1};
        apply(zero3, zero3, p, q);
        test.check(near(p[0], 10) && near(p[1], 20) && near(p[2], 30), "zero offset keeps the position");
        test.check(near(q[0], 0) && near(q[1], 0) && near(q[2], 0) && near(q[3], 1), "zero offset keeps the rotation");
    }

    {
        float p[3] = {0, 0, 0};
        float q[4] = {0, 0, 0, 1};
        const float t[3] = {1, 2, 3};
        apply(t, zero3, p, q);
        test.check(near(p[0], 1) && near(p[1], 2) && near(p[2], 3), "translation offset moves the pose");
        test.check(near(q[0], 0) && near(q[1], 0) && near(q[2], 0) && near(q[3], 1), "translation offset keeps the rotation");
    }

    {
        float p[3] = {0, 0, 0};
        float q[4];
        Quat::fill(q);
        Quat::rotateY(q, q, float(M_PI) / 2);
        const float t[3] = {1, 0, 0};
        apply(t, zero3, p, q);
        test.check(near(p[0], 0) && near(p[1], 0) && near(p[2], -1),
                   "translation offset turns with the snapped rotation");
        test.check(near(q[1], std::sin(float(M_PI) / 4)) && near(q[3], std::cos(float(M_PI) / 4)),
                   "base rotation kept");
    }

    {
        float p[3] = {0, 0, 0};
        float q[4] = {0, 0, 0, 1};
        const float rotY[3] = {0, 90, 0};
        apply(zero3, rotY, p, q);
        test.check(near(p[0], 0) && near(p[1], 0) && near(p[2], 0), "rotation offset keeps the position");
        test.check(near(q[1], std::sin(float(M_PI) / 4)) && near(q[3], std::cos(float(M_PI) / 4)),
                   "Y rotation offset turns the pose");
    }

    {
        float p[3] = {0, 0, 0};
        float q[4] = {0, 0, 0, 1};
        const float rotX[3] = {90, 0, 0};
        apply(zero3, rotX, p, q);
        test.check(near(q[0], std::sin(float(M_PI) / 4)) && near(q[3], std::cos(float(M_PI) / 4)),
                   "X rotation offset turns the pose");
    }

    {
        float p[3] = {0, 0, 0};
        float q[4] = {0, 0, 0, 1};
        const float rotZ[3] = {0, 0, 90};
        apply(zero3, rotZ, p, q);
        test.check(near(q[2], std::sin(float(M_PI) / 4)) && near(q[3], std::cos(float(M_PI) / 4)),
                   "Z rotation offset turns the pose");
    }

    {
        float p[3] = {0, 0, 0};
        float q[4];
        Quat::fill(q);
        Quat::rotateY(q, q, float(M_PI) / 2);
        const float t[3] = {1, 0, 0};
        const float rotY[3] = {0, 90, 0};
        apply(t, rotY, p, q);
        test.check(near(p[0], 0) && near(p[1], 0) && near(p[2], -1),
                   "translation offset uses the snapped rotation, not the rotation offset");
        test.check(near(q[1], 1) && near(q[3], 0),
                   "rotation offset adds to the snapped rotation");
    }

    {
        TSectionDAT definitions{false, false};
        TSection straight{10, 0, 10.0f, 0.0f};
        definitions.sekcja[10] = &straight;
        TDB db(&definitions, false);
        db.loaded = true;
        float start[3] = {0, 0, 0};
        float frame[3] = {0, 0, 0};
        int ends[2] = {0, 1};
        int last = db.newTrack(0, 0, start, frame, ends, 20, 10, 100);
        for(int i = 1; i < 5; ++i)
            last = db.appendTrack(last, ends, 20, 10, 100 + i);

        Tile tileObject;
        tileObject.initNew();
        tileObject.x = 0;
        tileObject.z = 0;

        DragRoute route;
        route.testTile = &tileObject;
        route.setDatabases(&db);
        route.placementStickToTarget = true;
        route.placementAutoTargetType = 0;
        route.placementAutoTwoPointRot = true;
        route.placementAutoLength = 10.0f;
        route.placementAutoTranslationOffset[0] = 0;
        route.placementAutoTranslationOffset[1] = 0;
        route.placementAutoTranslationOffset[2] = 0;
        route.placementAutoRotationOffset[0] = 0;
        route.placementAutoRotationOffset[1] = 0;
        route.placementAutoRotationOffset[2] = 0;

        WorldObj obj;
        obj.typeID = WorldObj::sstatic;
        obj.UiD = 42;
        obj.x = 0;
        obj.y = 0;
        obj.position[0] = 0;
        obj.position[1] = 0;
        obj.position[2] = 0;
        Quat::fill(obj.qDirection);
        float pointer[3] = {0, 0, -20};

        const bool oldManualOffsets = Game::manualPlacementOffsets;
        Game::manualPlacementOffsets = false;
        route.dragWorldObject(&obj, 0, 0, pointer);
        float basePos[3];
        float baseQ[4];
        copy3(basePos, obj.position);
        copy4(baseQ, obj.qDirection);

        route.placementAutoTranslationOffset[0] = 1.0f;
        route.placementAutoRotationOffset[1] = 90.0f;
        route.dragWorldObject(&obj, 0, 0, pointer);
        test.check(same3(obj.position, basePos) && same4(obj.qDirection, baseQ),
                   "drag ignores placement offsets when the setting is off");

        Game::manualPlacementOffsets = true;
        route.dragWorldObject(&obj, 0, 0, pointer);
        const float expectedPos[3] = {basePos[0] + 1.0f, basePos[1], basePos[2]};
        const float expectedQ[4] = {0, std::sin(float(M_PI) / 4), 0, std::cos(float(M_PI) / 4)};
        float firstPos[3];
        float firstQ[4];
        copy3(firstPos, obj.position);
        copy4(firstQ, obj.qDirection);
        test.check(same3(obj.position, expectedPos),
                   "dragging a snapped object applies the translation offset");
        test.check(same4(obj.qDirection, expectedQ),
                   "dragging a snapped object applies the rotation offset");

        route.dragWorldObject(&obj, 0, 0, pointer);
        test.check(same3(obj.position, firstPos) && same4(obj.qDirection, firstQ),
                   "repeated drag updates do not accumulate the offset");

        pointer[2] = -25.0f;
        route.dragWorldObject(&obj, 0, 0, pointer);
        test.check(near(obj.position[0], expectedPos[0]) && near(obj.position[2], expectedPos[2] - 5.0f)
                        && same4(obj.qDirection, expectedQ),
                   "dragging along the target keeps one offset and follows the track");
        Game::manualPlacementOffsets = oldManualOffsets;
    }

    {
        auto yawForTrackFrame = [](float frameYaw, float *outQ) {
            TSectionDAT definitions{false, false};
            TSection straight{10, 0, 10.0f, 0.0f};
            definitions.sekcja[10] = &straight;
            TDB db(&definitions, false);
            db.loaded = true;
            float start[3] = {0, 0, 0};
            float frame[3] = {0, frameYaw, 0};
            int ends[2] = {0, 1};
            int last = db.newTrack(0, 0, start, frame, ends, 20, 10, 100);
            for (int i = 1; i < 5; ++i)
                last = db.appendTrack(last, ends, 20, 10, 100 + i);
            DragRoute route;
            route.setDatabases(&db);
            route.placementAutoLength = 50.0f;
            float *posT = Vec2::fromValues(0, 0);
            float pos[3] = {0, 0, 0};
            float tpos[3] = {0, 0, 0};
            if (db.findNearestPositionOnTDB(posT, pos, NULL, tpos) < 0)
                return false;
            return route.targetTwoPointRotation(&db, tpos, outQ);
        };
        float plusQ[4];
        float minusQ[4];
        const float nearX = float(M_PI) / 2.0f;
        const bool plusOk = yawForTrackFrame(nearX + 1.0e-7f, plusQ);
        const bool minusOk = yawForTrackFrame(nearX - 1.0e-7f, minusQ);
        test.check(plusOk && minusOk && same4(plusQ, minusQ),
                   "two point rotation stays continuous on a horizontal track");
    }

    return test.finish();
}
