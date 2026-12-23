/*  This file is part of TSRE5.
 *
 *  TSRE5 - train sim game engine and MSTS/OR Editors.
 *  Copyright (C) 2016 Piotr Gadecki <pgadecki@gmail.com>
 *
 *  Licensed under GNU General Public License 3.0 or later.
 *
 *  See LICENSE.md or https://www.gnu.org/licenses/gpl.html
 */

#ifndef OBJECTGROUP_H
#define OBJECTGROUP_H

#include <QString>
#include <QStringList>
#include <QVector>
#include <tsre/world/Ref.h>

class WorldObj;

// A saved group of ordinary scenery models (Static, Gantry, CollideObject),
// stored as JSON files in the software directory's groups/ folder. The group
// is placed as one unit and then its members are ordinary route objects.
// Member 0 is the anchor: the last model selected when the group was made.
class ObjectGroup {
public:
    struct Member {
        QString type;
        QString fileName;
        unsigned int staticFlags = 0;
        float position[3] = {0, 0, 0};
        float qDirection[4] = {0, 0, 0, 1};
        int staticDetailLevel = -1;
        unsigned int vDbId = 4294967295u;
        float tsreLightRange = 0.0f;
        int tsreLightSchedule = 0;
        QString tsreRepaint;
        int tsreWalk = 0;
        int tsreCollision = 0;
        int collideFlags = 0;
        int collideFunction = 0;
    };

    QString name;
    QVector<Member> members;

    static QString directoryPath();
    static QString filePathForName(const QString &name, const QString &directory = QString());
    static QString sanitizeName(const QString &name);
    static QStringList listNames(const QString &directory = QString());
    static bool exists(const QString &name, const QString &directory = QString());
    static bool isGroupable(const WorldObj *obj);
    static bool isGroupItem(const Ref::RefItem *item);
    static Ref::RefItem groupRefItem(const QString &name);
    static bool save(const QString &name, const QVector<WorldObj *> &objects,
                     const WorldObj *anchor, QString *error = nullptr,
                     const QString &directory = QString());
    static bool load(const QString &name, ObjectGroup *group,
                     QString *error = nullptr, const QString &directory = QString());
    static bool loadItem(const Ref::RefItem *item, ObjectGroup *group,
                         QString *error = nullptr, const QString &directory = QString());
    // World positions are internal coordinates (tile * 2048 + object position).
    // member data is relative to the anchor in the anchor's local frame.
    static void relativeFromWorld(const double memberWorld[3], const float memberQ[4],
                                  const double anchorWorld[3], const float anchorQ[4],
                                  float relPos[3], float relQ[4]);
    static void worldFromRelative(const float relPos[3], const float relQ[4],
                                  const double anchorWorld[3], const float anchorQ[4],
                                  double world[3], float worldQ[4]);
};

#endif	/* OBJECTGROUP_H */
