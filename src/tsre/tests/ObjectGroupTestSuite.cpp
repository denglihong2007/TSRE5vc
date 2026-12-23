#include <tsre/tests/ObjectGroupTestSuite.h>

#include <tsre/tests/TokenTestSupport.h>
#include <tsre/Game.h>
#include <tsre/math3d/GLMatrix.h>
#include <tsre/shape/ShapeLib.h>
#include <tsre/tdb/TDB.h>
#include <tsre/tdb/TSection.h>
#include <tsre/tdb/TSectionDAT.h>
#include <tsre/world/Route.h>
#include <tsre/world/Tile.h>
#include <tsre/world/objects/GroupObj.h>
#include <tsre/world/objects/ObjectGroup.h>
#include <tsre/world/objects/StaticObj.h>
#include <QDir>
#include <QFile>
#include <QTemporaryDir>
#include <cmath>

namespace {

class GroupPlaceRoute : public Route {
public:
    QHash<int, Tile *> testTiles;
    Tile *requestTile(int x, int z, bool = true) override {
        const int key = x * 10000 + z;
        auto found = testTiles.find(key);
        if (found != testTiles.end())
            return found.value();
        Tile *tileObject = new Tile();
        tileObject->x = x;
        tileObject->z = z;
        tileObject->initNew();
        testTiles.insert(key, tileObject);
        tile.insert(key, tileObject);
        return tileObject;
    }
    void setDatabases(TDB *db) {
        trackDB = db;
        roadDB = db;
    }
    ~GroupPlaceRoute() override {
        qDeleteAll(testTiles);
        tile.clear();
    }
};

bool near(float a, float b, float eps = 0.001f) {
    return std::fabs(a - b) <= eps;
}

bool same3(const float *a, const float *b, float eps = 0.001f) {
    return near(a[0], b[0], eps) && near(a[1], b[1], eps) && near(a[2], b[2], eps);
}

bool same3d(const double *a, const double *b, double eps = 0.002) {
    return std::fabs(a[0] - b[0]) <= eps
            && std::fabs(a[1] - b[1]) <= eps
            && std::fabs(a[2] - b[2]) <= eps;
}

bool same4(const float *a, const float *b, float eps = 0.001f) {
    const float dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
    return std::fabs(std::fabs(dot) - 1.0f) <= eps * 4;
}

StaticObj makeStatic(const QString &type, WorldObj::TypeID typeID, const QString &fileName) {
    StaticObj obj;
    obj.type = type;
    obj.typeID = typeID;
    obj.fileName = fileName;
    return obj;
}

}

int TsreTests::runObjectGroupSuite(bool verbose) {
    TokenTest::Suite test{"[tests:object-group]", verbose};

    test.check(ObjectGroup::sanitizeName("  bridge:one/two  ") == "bridge_one_two",
               "group name replaces invalid file name characters");
    test.check(ObjectGroup::sanitizeName("车站") == QString::fromUtf8("车站"),
               "group name keeps non-Latin characters");
    test.check(ObjectGroup::sanitizeName("name.group") == "name",
               "group name strips a .group suffix");
    test.check(ObjectGroup::sanitizeName(" ... ") == QString(),
               "group name cannot be empty or dots");

    {
        double anchorWorld[3] = {1000.0, 10.0, -2000.0};
        float anchorQ[4] = {0, 0, 0, 1};
        Quat::rotateY(anchorQ, anchorQ, float(M_PI) / 2.0f);
        double memberWorld[3] = {1010.0, 15.0, -2010.0};
        float memberQ[4] = {0, 0, 0, 1};
        Quat::rotateY(memberQ, memberQ, float(M_PI) / 4.0f);
        float relPos[3];
        float relQ[4];
        ObjectGroup::relativeFromWorld(memberWorld, memberQ, anchorWorld, anchorQ, relPos, relQ);
        double restoredWorld[3];
        float restoredQ[4];
        ObjectGroup::worldFromRelative(relPos, relQ, anchorWorld, anchorQ, restoredWorld, restoredQ);
        test.check(same3d(restoredWorld, memberWorld),
                   "relative transform round-trips a rotated member's world position");
        test.check(same4(restoredQ, memberQ),
                   "relative transform round-trips a rotated member's orientation");

        float unrotatedPos[3];
        float unrotatedQ[4];
        float zeroQ[4] = {0, 0, 0, 1};
        ObjectGroup::relativeFromWorld(memberWorld, memberQ, anchorWorld, zeroQ,
                                       unrotatedPos, unrotatedQ);
        test.check(!same3(unrotatedPos, relPos, 0.01f),
                   "anchor orientation changes the member's relative transform");

        // Placing the group with another anchor pose rotates the whole group
        // by the anchor's change of orientation.
        double newAnchorWorld[3] = {-500.0, 20.0, 700.0};
        float newAnchorQ[4] = {0, 0, 0, 1};
        Quat::rotateY(newAnchorQ, newAnchorQ, float(M_PI) / 3.0f);
        double newMemberWorld[3];
        float newMemberQ[4];
        ObjectGroup::worldFromRelative(relPos, relQ, newAnchorWorld, newAnchorQ,
                                       newMemberWorld, newMemberQ);
        float oldInverseQ[4];
        Quat::invert(oldInverseQ, anchorQ);
        float deltaQ[4];
        Quat::multiply(deltaQ, newAnchorQ, oldInverseQ);
        float oldOffset[3] = {
            float(memberWorld[0] - anchorWorld[0]),
            float(memberWorld[1] - anchorWorld[1]),
            float(memberWorld[2] - anchorWorld[2])};
        float rotatedOffset[3];
        Vec3::transformQuat(rotatedOffset, oldOffset, deltaQ);
        double expectedWorld[3] = {
            newAnchorWorld[0] + rotatedOffset[0],
            newAnchorWorld[1] + rotatedOffset[1],
            newAnchorWorld[2] + rotatedOffset[2]};
        float expectedQ[4];
        Quat::multiply(expectedQ, deltaQ, memberQ);
        test.check(same3d(newMemberWorld, expectedWorld, 0.01),
                   "placing with a rotated anchor rotates the member with the group");
        test.check(same4(newMemberQ, expectedQ),
                   "member orientation follows the group's anchor rotation");
    }

    QTemporaryDir temp(QDir::current().filePath(
            QStringLiteral("object-group-test-XXXXXX")));
    test.check(temp.isValid(), "temporary group folder created");
    if (temp.isValid()) {
        StaticObj anchor = makeStatic("static", WorldObj::sstatic, "shapes/anchor.s");
        anchor.x = 10;
        anchor.y = -5;
        anchor.position[0] = 100;
        anchor.position[1] = 2;
        anchor.position[2] = 200;
        Quat::fill(anchor.qDirection);
        Quat::rotateY(anchor.qDirection, anchor.qDirection, float(M_PI) / 2.0f);
        anchor.staticFlags = 0x123;
        anchor.staticDetailLevel = 3;
        anchor.vDbId = 77;
        anchor.tsreLightRange = 12.5f;
        anchor.tsreLightSchedule = 2;
        anchor.tsreRepaint = "skin";
        anchor.tsreWalk = 1;
        anchor.tsreCollision = 2;
        anchor.collideFlags = 5;
        anchor.collideFunction = 1;

        StaticObj member = makeStatic("gantry", WorldObj::gantry, "other.s");
        member.x = 11;
        member.y = -5;
        member.position[0] = -800;
        member.position[1] = 3;
        member.position[2] = 150;
        Quat::fill(member.qDirection);
        Quat::rotateY(member.qDirection, member.qDirection, float(M_PI) / 4.0f);
        member.staticFlags = 0x456;

        QVector<WorldObj *> objects;
        objects.push_back(&member);
        objects.push_back(&anchor);
        QString error;
        test.check(ObjectGroup::save("My Group: 1", objects, &anchor, &error, temp.path()),
                   "saving a group writes its JSON file");
        test.check(ObjectGroup::exists("My Group_ 1", temp.path()),
                   "saved group is listed by its sanitized name");
        test.check(ObjectGroup::listNames(temp.path()).contains("My Group_ 1"),
                   "saved group appears in the group folder listing");

        ObjectGroup loaded;
        test.check(ObjectGroup::load("My Group_ 1", &loaded, &error, temp.path()),
                   "saved group loads back");
        test.check(loaded.members.size() == 2,
                   "loaded group has every member");
        if (loaded.members.size() == 2) {
            const ObjectGroup::Member &anchorMember = loaded.members[0];
            const ObjectGroup::Member &other = loaded.members[1];
            test.check(anchorMember.type == "static" && anchorMember.fileName == "shapes/anchor.s",
                       "anchor is stored first with its model");
            test.check(anchorMember.position[0] == 0.0f && anchorMember.position[1] == 0.0f
                       && anchorMember.position[2] == 0.0f
                       && anchorMember.qDirection[3] == 1.0f,
                       "anchor is stored at the group's origin");
            test.check(anchorMember.staticFlags == 0x123u
                       && anchorMember.staticDetailLevel == 3
                       && anchorMember.vDbId == 77u
                       && near(anchorMember.tsreLightRange, 12.5f)
                       && anchorMember.tsreLightSchedule == 2
                       && anchorMember.tsreRepaint == "skin"
                       && anchorMember.tsreWalk == 1
                       && anchorMember.tsreCollision == 2
                       && anchorMember.collideFlags == 5
                       && anchorMember.collideFunction == 1,
                       "static object properties survive the group file");
            test.check(other.type == "gantry" && other.fileName == "other.s"
                       && other.staticFlags == 0x456u,
                       "other members keep their type, model and flags");

            const double anchorWorld[3] = {
                10.0 * 2048.0 + anchor.position[0],
                anchor.position[1],
                -5.0 * 2048.0 + anchor.position[2]};
            const double memberWorld[3] = {
                11.0 * 2048.0 + member.position[0],
                member.position[1],
                -5.0 * 2048.0 + member.position[2]};
            float expectedPos[3];
            float expectedQ[4];
            ObjectGroup::relativeFromWorld(memberWorld, member.qDirection, anchorWorld,
                                           anchor.qDirection, expectedPos, expectedQ);
            test.check(same3(other.position, expectedPos, 0.01f),
                       "member offset is relative to the anchor across tiles");
            test.check(same4(other.qDirection, expectedQ),
                       "member orientation is relative to the anchor");

            Ref::RefItem item = ObjectGroup::groupRefItem(loaded.name);
            test.check(ObjectGroup::isGroupItem(&item),
                       "palette item for a group is recognized");
            ObjectGroup fromItem;
            test.check(ObjectGroup::loadItem(&item, &fromItem, &error, temp.path())
                       && fromItem.members.size() == 2,
                       "a group loads from its palette item");
        }

        StaticObj track = makeStatic("trackobj", WorldObj::trackobj, "track.s");
        QVector<WorldObj *> unsupported;
        unsupported.push_back(&member);
        unsupported.push_back(&track);
        test.check(!ObjectGroup::save("Unsupported", unsupported, &track, &error, temp.path()),
                   "non-scenery objects cannot be saved in a group");

        ObjectGroup missing;
        test.check(!ObjectGroup::load("Does Not Exist", &missing, &error, temp.path()),
                   "loading a missing group fails cleanly");

        // Placing a saved group on a fake route with real tiles: the anchor
        // takes the placement pose, the member keeps its relative pose across
        // tiles and turns with the anchor.
        {
            const QString oldRoot = Game::root;
            const QString oldRoute = Game::route;
            ShapeLib *oldShapeLib = Game::currentShapeLib;
            const bool oldManualOffsets = Game::manualPlacementOffsets;
            Game::root = temp.path();
            Game::route = QStringLiteral("grouptest");
            ShapeLib shapeLib;
            Game::currentShapeLib = &shapeLib;
            Game::manualPlacementOffsets = false;

            GroupPlaceRoute placeRoute;
            float pointer[3] = {10.0f, 5.0f, 20.0f};
            float rotation[4] = {0, 0, 0, 1};
            QVector<WorldObj *> placed = placeRoute.placeGroupObject(
                    0, 0, pointer, rotation, 0.0f, loaded, &error);
            test.check(placed.size() == 2,
                       "a saved group places every member");
            if (placed.size() == 2) {
                WorldObj *placedAnchor = placed[0];
                WorldObj *placedMember = placed[1];
                test.check(placedAnchor->x == 0 && placedAnchor->y == 0
                           && near(placedAnchor->position[0], 10.0f)
                           && near(placedAnchor->position[1], 5.0f)
                           && near(placedAnchor->position[2], 20.0f),
                           "the anchor lands at the pointer pose");
                test.check(placedAnchor->staticFlags == 0x123u
                           && placedAnchor->staticDetailLevel == 3
                           && placedAnchor->tsreRepaint == "skin",
                           "placed anchor keeps its saved properties");

                const double anchorWorld[3] = {
                    double(placedAnchor->x) * 2048.0 + placedAnchor->position[0],
                    placedAnchor->position[1],
                    double(placedAnchor->y) * 2048.0 + placedAnchor->position[2]};
                double expectedWorld[3];
                float expectedQ[4];
                ObjectGroup::worldFromRelative(loaded.members[1].position,
                                               loaded.members[1].qDirection,
                                               anchorWorld, placedAnchor->qDirection,
                                               expectedWorld, expectedQ);
                const double placedWorld[3] = {
                    double(placedMember->x) * 2048.0 + placedMember->position[0],
                    placedMember->position[1],
                    double(placedMember->y) * 2048.0 + placedMember->position[2]};
                const int expectedTileX = int(std::floor((expectedWorld[0] + 1024.0) / 2048.0));
                const int expectedTileZ = int(std::floor((expectedWorld[2] + 1024.0) / 2048.0));
                test.check((expectedTileX != placedAnchor->x || expectedTileZ != placedAnchor->y)
                           && placedMember->x == expectedTileX && placedMember->y == expectedTileZ,
                           "a member crossing the tile border lands in the expected tile");
                test.check(same3d(placedWorld, expectedWorld, 0.01),
                           "the member lands at its anchor-relative world position");
                test.check(same4(placedMember->qDirection, expectedQ),
                           "the member keeps its anchor-relative orientation");
            }

            if (placed.size() == 2) {
                GroupObj *group = new GroupObj();
                group->addObject(placed[0]);
                group->addObject(placed[1]);
                test.check(group->getPosition() == placed[0]->position
                           && group->getPositionX() == placed[0]->x
                           && group->getPositionZ() == placed[0]->y,
                           "the placed group pivots on its anchor");

                const double oldAnchorWorld[3] = {
                    double(placed[0]->x) * 2048.0 + placed[0]->position[0],
                    placed[0]->position[1],
                    double(placed[0]->y) * 2048.0 + placed[0]->position[2]};
                const double oldMemberWorld[3] = {
                    double(placed[1]->x) * 2048.0 + placed[1]->position[0],
                    placed[1]->position[1],
                    double(placed[1]->y) * 2048.0 + placed[1]->position[2]};
                float dragPos[3] = {100.0f, 7.0f, -50.0f};
                placeRoute.dragWorldObject(group, 2, -1, dragPos);
                const double draggedAnchorWorld[3] = {
                    2.0 * 2048.0 + dragPos[0],
                    dragPos[1],
                    -1.0 * 2048.0 + dragPos[2]};
                const double draggedMemberWorld[3] = {
                    oldMemberWorld[0] + draggedAnchorWorld[0] - oldAnchorWorld[0],
                    oldMemberWorld[1] + draggedAnchorWorld[1] - oldAnchorWorld[1],
                    oldMemberWorld[2] + draggedAnchorWorld[2] - oldAnchorWorld[2]};
                const double movedAnchor[3] = {
                    double(placed[0]->x) * 2048.0 + placed[0]->position[0],
                    placed[0]->position[1],
                    double(placed[0]->y) * 2048.0 + placed[0]->position[2]};
                const double movedMember[3] = {
                    double(placed[1]->x) * 2048.0 + placed[1]->position[0],
                    placed[1]->position[1],
                    double(placed[1]->y) * 2048.0 + placed[1]->position[2]};
                test.check(same3d(movedAnchor, draggedAnchorWorld, 0.01)
                           && same3d(movedMember, draggedMemberWorld, 0.01),
                           "dragging a placed multi-tile group moves every member in world space");
                test.check(placed[0]->x == 2 && placed[0]->y == -1
                           && placed[1]->x == int(std::floor((draggedMemberWorld[0] + 1024.0) / 2048.0))
                           && placed[1]->y == int(std::floor((draggedMemberWorld[2] + 1024.0) / 2048.0)),
                           "dragged members are reassigned to their target tiles");

                float rotQ[4];
                Quat::fill(rotQ);
                Quat::rotateY(rotQ, rotQ, float(M_PI) / 2.0f);
                float offset[3] = {
                    float(oldMemberWorld[0] - oldAnchorWorld[0]),
                    float(oldMemberWorld[1] - oldAnchorWorld[1]),
                    float(oldMemberWorld[2] - oldAnchorWorld[2])};
                float rotatedOffset[3];
                Vec3::transformQuat(rotatedOffset, offset, rotQ);
                const double rotatedMemberWorld[3] = {
                    draggedAnchorWorld[0] + rotatedOffset[0],
                    draggedAnchorWorld[1] + rotatedOffset[1],
                    draggedAnchorWorld[2] + rotatedOffset[2]};
                group->rotate(0, float(M_PI) / 2.0f, 0);
                const double afterRotateAnchor[3] = {
                    double(placed[0]->x) * 2048.0 + placed[0]->position[0],
                    placed[0]->position[1],
                    double(placed[0]->y) * 2048.0 + placed[0]->position[2]};
                const double afterRotateMember[3] = {
                    double(placed[1]->x) * 2048.0 + placed[1]->position[0],
                    placed[1]->position[1],
                    double(placed[1]->y) * 2048.0 + placed[1]->position[2]};
                test.check(same3d(afterRotateAnchor, draggedAnchorWorld, 0.01)
                           && same3d(afterRotateMember, rotatedMemberWorld, 0.01),
                           "rotating a multi-tile group turns members around the anchor");

                float identityQ[4] = {0, 0, 0, 1};
                group->setQdirection(identityQ);
                const double afterSetQAnchor[3] = {
                    double(placed[0]->x) * 2048.0 + placed[0]->position[0],
                    placed[0]->position[1],
                    double(placed[0]->y) * 2048.0 + placed[0]->position[2]};
                const double afterSetQMember[3] = {
                    double(placed[1]->x) * 2048.0 + placed[1]->position[0],
                    placed[1]->position[1],
                    double(placed[1]->y) * 2048.0 + placed[1]->position[2]};
                test.check(same3d(afterSetQAnchor, draggedAnchorWorld, 0.01)
                           && same3d(afterSetQMember, draggedMemberWorld, 0.01),
                           "setting a multi-tile group's rotation turns members around the anchor");
                delete group;
            }

            float rotated[4] = {0, 0, 0, 1};
            Quat::rotateY(rotated, rotated, float(M_PI) / 2.0f);
            QVector<WorldObj *> turned = placeRoute.placeGroupObject(
                    0, 0, pointer, rotated, 0.0f, loaded, &error);
            test.check(turned.size() == 2,
                       "a saved group places again with another rotation");
            if (turned.size() == 2) {
                const double anchorWorld[3] = {
                    double(turned[0]->x) * 2048.0 + turned[0]->position[0],
                    turned[0]->position[1],
                    double(turned[0]->y) * 2048.0 + turned[0]->position[2]};
                double expectedWorld[3];
                float expectedQ[4];
                ObjectGroup::worldFromRelative(loaded.members[1].position,
                                               loaded.members[1].qDirection,
                                               anchorWorld, turned[0]->qDirection,
                                               expectedWorld, expectedQ);
                const double placedWorld[3] = {
                    double(turned[1]->x) * 2048.0 + turned[1]->position[0],
                    turned[1]->position[1],
                    double(turned[1]->y) * 2048.0 + turned[1]->position[2]};
                test.check(same3d(placedWorld, expectedWorld, 0.01)
                           && same4(turned[1]->qDirection, expectedQ),
                           "rotating the placement turns the whole group");
                test.check(!near(placedWorld[0], 1248.0, 1.0)
                           || !near(placedWorld[2], 150.0, 1.0),
                           "the rotated member moved from its unrotated place");
            }

            // Stick To Target with placement offsets: the group anchor follows
            // the same snapped pose as a single object, and dragging the
            // snapped group applies the offsets without losing its snapping.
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
                for (int i = 1; i < 5; ++i)
                    last = db.appendTrack(last, ends, 20, 10, 100 + i);

                GroupPlaceRoute stickRoute;
                stickRoute.setDatabases(&db);
                stickRoute.placementStickToTarget = true;
                stickRoute.placementAutoTargetType = 0;
                stickRoute.placementAutoTwoPointRot = true;
                stickRoute.placementAutoLength = 10.0f;
                stickRoute.placementAutoTranslationOffset[0] = 2.0f;
                stickRoute.placementAutoTranslationOffset[1] = 1.0f;
                stickRoute.placementAutoTranslationOffset[2] = -3.0f;
                stickRoute.placementAutoRotationOffset[0] = 0.0f;
                stickRoute.placementAutoRotationOffset[1] = 30.0f;
                stickRoute.placementAutoRotationOffset[2] = 0.0f;
                Game::manualPlacementOffsets = true;

                Ref::RefItem anchorRef;
                anchorRef.type = "static";
                anchorRef.filename.push_back("shapes/anchor.s");
                float singlePointer[3] = {0, 0, -20};
                float singleRot[4] = {0, 0, 0, 1};
                WorldObj *single = stickRoute.placeObjectManual(
                        0, 0, singlePointer, singleRot, 0, &anchorRef);

                float groupPointer[3] = {0, 0, -20};
                float groupRot[4] = {0, 0, 0, 1};
                float identityRot[4] = {0, 0, 0, 1};
                QVector<WorldObj *> snapped = stickRoute.placeGroupObject(
                        0, 0, groupPointer, groupRot, 0, loaded, &error);
                test.check(near(groupPointer[0], 0.0f) && near(groupPointer[2], -20.0f)
                           && same4(groupRot, identityRot),
                           "placing a snapped group leaves the pointer and rotation untouched");
                test.check(single != NULL && snapped.size() == 2,
                           "a group places with Stick To Target and offsets");
                if (single != NULL && snapped.size() == 2) {
                    const double singleWorld[3] = {
                        double(single->x) * 2048.0 + single->position[0],
                        single->position[1],
                        double(single->y) * 2048.0 + single->position[2]};
                    const double anchorWorld[3] = {
                        double(snapped[0]->x) * 2048.0 + snapped[0]->position[0],
                        snapped[0]->position[1],
                        double(snapped[0]->y) * 2048.0 + snapped[0]->position[2]};
                    test.check(same3d(anchorWorld, singleWorld, 0.01)
                               && same4(snapped[0]->qDirection, single->qDirection),
                               "the group anchor lands on the snapped offset pose");
                    test.check(!near(float(anchorWorld[0]), 0.0f, 0.01f)
                               || !near(float(anchorWorld[2]), -20.0f, 0.01f),
                               "Stick To Target offsets move the group anchor");
                    double expectedWorld[3];
                    float expectedQ[4];
                    ObjectGroup::worldFromRelative(loaded.members[1].position,
                                                   loaded.members[1].qDirection,
                                                   anchorWorld, snapped[0]->qDirection,
                                                   expectedWorld, expectedQ);
                    const double memberWorld[3] = {
                        double(snapped[1]->x) * 2048.0 + snapped[1]->position[0],
                        snapped[1]->position[1],
                        double(snapped[1]->y) * 2048.0 + snapped[1]->position[2]};
                    test.check(same3d(memberWorld, expectedWorld, 0.01)
                               && same4(snapped[1]->qDirection, expectedQ),
                               "group members follow the snapped offset anchor");

                    WorldObj dragProxy;
                    dragProxy.typeID = WorldObj::sstatic;
                    dragProxy.x = snapped[0]->x;
                    dragProxy.y = snapped[0]->y;
                    Vec3::copy(dragProxy.position, snapped[0]->position);
                    Quat::copy(dragProxy.qDirection, snapped[0]->qDirection);
                    float dragPointerSingle[3] = {0, 0, -35};
                    float dragPointerGroup[3] = {0, 0, -35};
                    stickRoute.dragWorldObject(&dragProxy, 0, 0, dragPointerSingle);
                    GroupObj *snappedGroup = new GroupObj();
                    snappedGroup->addObject(snapped[0]);
                    snappedGroup->addObject(snapped[1]);
                    stickRoute.dragWorldObject(snappedGroup, 0, 0, dragPointerGroup);
                    const double draggedSingleWorld[3] = {
                        double(dragProxy.x) * 2048.0 + dragProxy.position[0],
                        dragProxy.position[1],
                        double(dragProxy.y) * 2048.0 + dragProxy.position[2]};
                    const double draggedAnchorWorld[3] = {
                        double(snapped[0]->x) * 2048.0 + snapped[0]->position[0],
                        snapped[0]->position[1],
                        double(snapped[0]->y) * 2048.0 + snapped[0]->position[2]};
                    test.check(same3d(draggedAnchorWorld, draggedSingleWorld, 0.01)
                               && same4(snapped[0]->qDirection, dragProxy.qDirection),
                               "dragging a snapped group applies offsets like a single object");
                    double draggedExpectedWorld[3];
                    float draggedExpectedQ[4];
                    ObjectGroup::worldFromRelative(loaded.members[1].position,
                                                   loaded.members[1].qDirection,
                                                   draggedAnchorWorld, snapped[0]->qDirection,
                                                   draggedExpectedWorld, draggedExpectedQ);
                    const double draggedMemberWorld[3] = {
                        double(snapped[1]->x) * 2048.0 + snapped[1]->position[0],
                        snapped[1]->position[1],
                        double(snapped[1]->y) * 2048.0 + snapped[1]->position[2]};
                    test.check(same3d(draggedMemberWorld, draggedExpectedWorld, 0.01)
                               && same4(snapped[1]->qDirection, draggedExpectedQ),
                               "dragging a snapped group keeps members in their relative pose");
                    bool repeatedMatch = true;
                    bool repeatedRelative = true;
                    for (float z = -25.0f; z >= -45.0f; z -= 5.0f) {
                        float stepSingle[3] = {0, 0, z};
                        float stepGroup[3] = {0, 0, z};
                        stickRoute.dragWorldObject(&dragProxy, 0, 0, stepSingle);
                        stickRoute.dragWorldObject(snappedGroup, 0, 0, stepGroup);
                        const double stepSingleWorld[3] = {
                            double(dragProxy.x) * 2048.0 + dragProxy.position[0],
                            dragProxy.position[1],
                            double(dragProxy.y) * 2048.0 + dragProxy.position[2]};
                        const double stepAnchorWorld[3] = {
                            double(snapped[0]->x) * 2048.0 + snapped[0]->position[0],
                            snapped[0]->position[1],
                            double(snapped[0]->y) * 2048.0 + snapped[0]->position[2]};
                        repeatedMatch = repeatedMatch
                                && same3d(stepAnchorWorld, stepSingleWorld, 0.01)
                                && same4(snapped[0]->qDirection, dragProxy.qDirection);
                        double stepExpected[3];
                        float stepExpectedQ[4];
                        ObjectGroup::worldFromRelative(loaded.members[1].position,
                                                       loaded.members[1].qDirection,
                                                       stepAnchorWorld, snapped[0]->qDirection,
                                                       stepExpected, stepExpectedQ);
                        const double stepMemberWorld[3] = {
                            double(snapped[1]->x) * 2048.0 + snapped[1]->position[0],
                            snapped[1]->position[1],
                            double(snapped[1]->y) * 2048.0 + snapped[1]->position[2]};
                        repeatedRelative = repeatedRelative
                                && same3d(stepMemberWorld, stepExpected, 0.01)
                                && same4(snapped[1]->qDirection, stepExpectedQ);
                    }
                    test.check(repeatedMatch,
                               "repeated drags along a snapped track follow it like a single object");
                    test.check(repeatedRelative,
                               "repeated snapped drags preserve the group's relative pose");
                    delete snappedGroup;
                }
            }

            // Far-away tiles: the group transforms must use tile-local
            // offsets, not a large float world coordinate that loses metres.
            {
                TSectionDAT definitions{false, false};
                TSection straight{10, 0, 10.0f, 0.0f};
                definitions.sekcja[10] = &straight;
                TDB db(&definitions, false);
                db.loaded = true;
                float start[3] = {0, 0, 0};
                float frame[3] = {0, 0, 0};
                int ends[2] = {0, 1};
                int last = db.newTrack(5000, -3000, start, frame, ends, 20, 10, 100);
                for (int i = 1; i < 5; ++i)
                    last = db.appendTrack(last, ends, 20, 10, 100 + i);

                GroupPlaceRoute farRoute;
                farRoute.setDatabases(&db);
                farRoute.placementStickToTarget = true;
                farRoute.placementAutoTargetType = 0;
                farRoute.placementAutoTwoPointRot = true;
                farRoute.placementAutoLength = 10.0f;
                farRoute.placementAutoTranslationOffset[0] = 3.0f;
                farRoute.placementAutoTranslationOffset[1] = 0.0f;
                farRoute.placementAutoTranslationOffset[2] = 0.0f;
                farRoute.placementAutoRotationOffset[0] = 0.0f;
                farRoute.placementAutoRotationOffset[1] = 0.0f;
                farRoute.placementAutoRotationOffset[2] = 0.0f;
                Game::manualPlacementOffsets = true;

                float pointer[3] = {0, 0, -20};
                float rotation[4] = {0, 0, 0, 1};
                QVector<WorldObj *> placedFar = farRoute.placeGroupObject(
                        5000, -3000, pointer, rotation, 0.0f, loaded, &error);
                test.check(placedFar.size() == 2,
                           "a group places on a far-away tile");
                if (placedFar.size() == 2) {
                    GroupObj *farGroup = new GroupObj();
                    farGroup->addObject(placedFar[0]);
                    farGroup->addObject(placedFar[1]);
                    bool straightPath = true;
                    bool relativeKept = true;
                    double firstAnchorX = 0.0;
                    bool haveFirst = false;
                    for (float z = -20.0f; z >= -45.0f; z -= 5.0f) {
                        float dragPointer[3] = {0, 0, z};
                        farRoute.dragWorldObject(farGroup, 5000, -3000, dragPointer);
                        const double anchorWorld[3] = {
                            double(placedFar[0]->x) * 2048.0 + placedFar[0]->position[0],
                            placedFar[0]->position[1],
                            double(placedFar[0]->y) * 2048.0 + placedFar[0]->position[2]};
                        if (!haveFirst) {
                            firstAnchorX = anchorWorld[0];
                            haveFirst = true;
                        } else if (!near(float(anchorWorld[0]), float(firstAnchorX), 0.01f)) {
                            straightPath = false;
                        }
                        double expectedWorld[3];
                        float expectedQ[4];
                        ObjectGroup::worldFromRelative(loaded.members[1].position,
                                                       loaded.members[1].qDirection,
                                                       anchorWorld, placedFar[0]->qDirection,
                                                       expectedWorld, expectedQ);
                        const double memberWorld[3] = {
                            double(placedFar[1]->x) * 2048.0 + placedFar[1]->position[0],
                            placedFar[1]->position[1],
                            double(placedFar[1]->y) * 2048.0 + placedFar[1]->position[2]};
                        relativeKept = relativeKept
                                && same3d(memberWorld, expectedWorld, 0.01)
                                && same4(placedFar[1]->qDirection, expectedQ);
                    }
                    test.check(straightPath,
                               "dragging along a snapped track has no perpendicular drift on far tiles");
                    test.check(relativeKept,
                               "far-tile group drags preserve the members' relative pose");
                    delete farGroup;
                }
            }

            Game::root = oldRoot;
            Game::route = oldRoute;
            Game::currentShapeLib = oldShapeLib;
            Game::manualPlacementOffsets = oldManualOffsets;
        }
    }

    return test.finish();
}
