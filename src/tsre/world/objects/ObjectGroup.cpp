/*  This file is part of TSRE5.
 *
 *  TSRE5 - train sim game engine and MSTS/OR Editors.
 *  Copyright (C) 2016 Piotr Gadecki <pgadecki@gmail.com>
 *
 *  Licensed under GNU General Public License 3.0 or later.
 *
 *  See LICENSE.md or https://www.gnu.org/licenses/gpl.html
 */

#include <tsre/world/objects/ObjectGroup.h>
#include <tsre/math3d/GLMatrix.h>
#include <tsre/world/objects/WorldObj.h>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QRegularExpression>
#include <QSaveFile>
#include <cmath>

namespace {

bool isGroupableType(const QString &type) {
    const QString lower = type.toLower();
    return lower == "static" || lower == "gantry" || lower == "collideobject";
}

QJsonArray vec3Json(const float *v) {
    QJsonArray array;
    array.append(double(v[0]));
    array.append(double(v[1]));
    array.append(double(v[2]));
    return array;
}

QJsonArray quatJson(const float *q) {
    QJsonArray array;
    array.append(double(q[0]));
    array.append(double(q[1]));
    array.append(double(q[2]));
    array.append(double(q[3]));
    return array;
}

bool readFloatArray(const QJsonValue &value, float *out, int count) {
    if (!value.isArray())
        return false;
    const QJsonArray array = value.toArray();
    if (array.size() != count)
        return false;
    for (int i = 0; i < count; ++i) {
        if (!array[i].isDouble())
            return false;
        const double number = array[i].toDouble();
        if (!std::isfinite(number))
            return false;
        out[i] = float(number);
    }
    return true;
}

QJsonObject memberToJson(const ObjectGroup::Member &member) {
    QJsonObject object;
    object["type"] = member.type;
    object["file"] = member.fileName;
    if (member.staticFlags != 0)
        object["staticFlags"] = double(member.staticFlags);
    object["position"] = vec3Json(member.position);
    object["qDirection"] = quatJson(member.qDirection);
    if (member.staticDetailLevel != -1)
        object["staticDetailLevel"] = member.staticDetailLevel;
    if (member.vDbId != 4294967295u)
        object["vDbId"] = double(member.vDbId);
    if (member.tsreLightRange != 0.0f)
        object["tsreLightRange"] = double(member.tsreLightRange);
    if (member.tsreLightSchedule != 0)
        object["tsreLightSchedule"] = member.tsreLightSchedule;
    if (!member.tsreRepaint.isEmpty())
        object["tsreRepaint"] = member.tsreRepaint;
    if (member.tsreWalk != 0)
        object["tsreWalk"] = member.tsreWalk;
    if (member.tsreCollision != 0)
        object["tsreCollision"] = member.tsreCollision;
    if (member.collideFlags != 0)
        object["collideFlags"] = member.collideFlags;
    if (member.collideFunction != 0)
        object["collideFunction"] = member.collideFunction;
    return object;
}

ObjectGroup::Member memberFromJson(const QJsonObject &object) {
    ObjectGroup::Member member;
    member.type = object.value("type").toString().toLower();
    member.fileName = object.value("file").toString();
    member.staticFlags = (unsigned int)object.value("staticFlags").toDouble(0);
    if (object.contains("position"))
        readFloatArray(object.value("position"), member.position, 3);
    if (object.contains("qDirection"))
        readFloatArray(object.value("qDirection"), member.qDirection, 4);
    member.staticDetailLevel = object.value("staticDetailLevel").toInt(-1);
    member.vDbId = (unsigned int)object.value("vDbId").toDouble(4294967295.0);
    member.tsreLightRange = float(object.value("tsreLightRange").toDouble(0.0));
    member.tsreLightSchedule = object.value("tsreLightSchedule").toInt(0);
    member.tsreRepaint = object.value("tsreRepaint").toString();
    member.tsreWalk = object.value("tsreWalk").toInt(0);
    member.tsreCollision = object.value("tsreCollision").toInt(0);
    member.collideFlags = object.value("collideFlags").toInt(0);
    member.collideFunction = object.value("collideFunction").toInt(0);
    return member;
}

ObjectGroup::Member memberFromObject(const WorldObj *obj) {
    ObjectGroup::Member member;
    member.type = obj->type.toLower();
    member.fileName = obj->fileName;
    member.staticFlags = obj->staticFlags;
    member.staticDetailLevel = obj->staticDetailLevel;
    member.vDbId = obj->vDbId;
    member.tsreLightRange = obj->tsreLightRange;
    member.tsreLightSchedule = obj->tsreLightSchedule;
    member.tsreRepaint = obj->tsreRepaint;
    member.tsreWalk = obj->tsreWalk;
    member.tsreCollision = obj->tsreCollision;
    member.collideFlags = obj->collideFlags;
    member.collideFunction = obj->collideFunction;
    return member;
}

void objectWorld(const WorldObj *obj, double world[3]) {
    world[0] = double(obj->x) * 2048.0 + obj->position[0];
    world[1] = obj->position[1];
    world[2] = double(obj->y) * 2048.0 + obj->position[2];
}

QString directoryOrDefault(const QString &directory) {
    return directory.isEmpty() ? ObjectGroup::directoryPath() : directory;
}

}

QString ObjectGroup::directoryPath() {
    return QDir::current().filePath(QStringLiteral("groups"));
}

QString ObjectGroup::sanitizeName(const QString &rawName) {
    QString name = rawName.trimmed();
    if (name.endsWith(".group", Qt::CaseInsensitive))
        name.chop(6);
    static const QRegularExpression invalid(QStringLiteral("[\\\\/:*?\"<>|\\x00-\\x1f]"));
    name.replace(invalid, QStringLiteral("_"));
    while (name.endsWith('.') || name.endsWith(' '))
        name.chop(1);
    name = name.trimmed();
    if (name == "." || name == "..")
        return QString();
    return name;
}

QString ObjectGroup::filePathForName(const QString &name, const QString &directory) {
    const QString safe = sanitizeName(name);
    if (safe.isEmpty())
        return QString();
    return QDir(directoryOrDefault(directory)).filePath(safe + QStringLiteral(".group"));
}

QStringList ObjectGroup::listNames(const QString &directory) {
    QStringList names;
    QDir dir(directoryOrDefault(directory));
    if (!dir.exists())
        return names;
    const QStringList entries = dir.entryList({QStringLiteral("*.group")}, QDir::Files);
    for (const QString &entry : entries) {
        const QString name = QFileInfo(entry).completeBaseName();
        if (!name.isEmpty())
            names.push_back(name);
    }
    names.sort(Qt::CaseInsensitive);
    return names;
}

bool ObjectGroup::exists(const QString &name, const QString &directory) {
    const QString path = filePathForName(name, directory);
    return !path.isEmpty() && QFileInfo::exists(path);
}

bool ObjectGroup::isGroupable(const WorldObj *obj) {
    if (obj == NULL || obj->typeObj != GameObj::worldobj)
        return false;
    if (obj->typeID != WorldObj::sstatic && obj->typeID != WorldObj::gantry
            && obj->typeID != WorldObj::collideobject)
        return false;
    return isGroupableType(obj->type);
}

bool ObjectGroup::isGroupItem(const Ref::RefItem *item) {
    return item != NULL && item->type.compare(QStringLiteral("group"), Qt::CaseInsensitive) == 0;
}

Ref::RefItem ObjectGroup::groupRefItem(const QString &name) {
    Ref::RefItem item;
    item.type = QStringLiteral("group");
    item.clas = QStringLiteral("groups");
    item.description = name;
    item.filename.push_back(name + QStringLiteral(".group"));
    item.editorGenerated = true;
    return item;
}

void ObjectGroup::relativeFromWorld(const double memberWorld[3], const float memberQ[4],
                                    const double anchorWorld[3], const float anchorQ[4],
                                    float relPos[3], float relQ[4]) {
    const float delta[3] = {
        float(memberWorld[0] - anchorWorld[0]),
        float(memberWorld[1] - anchorWorld[1]),
        float(memberWorld[2] - anchorWorld[2])};
    float inverse[4];
    Quat::invert(inverse, const_cast<float *>(anchorQ));
    Vec3::transformQuat(relPos, const_cast<float *>(delta), inverse);
    Quat::multiply(relQ, inverse, const_cast<float *>(memberQ));
}

void ObjectGroup::worldFromRelative(const float relPos[3], const float relQ[4],
                                    const double anchorWorld[3], const float anchorQ[4],
                                    double world[3], float worldQ[4]) {
    float rotated[3];
    Vec3::transformQuat(rotated, const_cast<float *>(relPos), const_cast<float *>(anchorQ));
    world[0] = anchorWorld[0] + rotated[0];
    world[1] = anchorWorld[1] + rotated[1];
    world[2] = anchorWorld[2] + rotated[2];
    Quat::multiply(worldQ, const_cast<float *>(anchorQ), const_cast<float *>(relQ));
}

bool ObjectGroup::save(const QString &name, const QVector<WorldObj *> &objects,
                       const WorldObj *anchor, QString *error,
                       const QString &directory) {
    const QString safeName = sanitizeName(name);
    if (safeName.isEmpty()) {
        if (error != nullptr)
            *error = QStringLiteral("Group name is empty.");
        return false;
    }
    if (anchor == nullptr || !objects.contains(const_cast<WorldObj *>(anchor))) {
        if (error != nullptr)
            *error = QStringLiteral("Group anchor is not one of its objects.");
        return false;
    }
    if (objects.size() < 2) {
        if (error != nullptr)
            *error = QStringLiteral("A group needs at least two objects.");
        return false;
    }
    for (WorldObj *obj : objects) {
        if (!isGroupable(obj)) {
            if (error != nullptr)
                *error = QStringLiteral("Unsupported object in group.");
            return false;
        }
    }

    double anchorWorld[3];
    objectWorld(anchor, anchorWorld);

    QJsonArray members;
    QVector<WorldObj *> ordered;
    ordered.push_back(const_cast<WorldObj *>(anchor));
    for (WorldObj *obj : objects) {
        if (obj != anchor)
            ordered.push_back(obj);
    }
    for (int i = 0; i < ordered.size(); ++i) {
        WorldObj *obj = ordered[i];
        Member member = memberFromObject(obj);
        if (i == 0) {
            member.position[0] = 0.0f;
            member.position[1] = 0.0f;
            member.position[2] = 0.0f;
            member.qDirection[0] = 0.0f;
            member.qDirection[1] = 0.0f;
            member.qDirection[2] = 0.0f;
            member.qDirection[3] = 1.0f;
        } else {
            double world[3];
            objectWorld(obj, world);
            relativeFromWorld(world, obj->qDirection, anchorWorld, anchor->qDirection,
                              member.position, member.qDirection);
        }
        members.append(memberToJson(member));
    }

    QJsonObject root;
    root["format"] = QStringLiteral("tsre.objectgroup");
    root["version"] = 1;
    root["name"] = safeName;
    root["members"] = members;

    const QString path = filePathForName(safeName, directory);
    QDir().mkpath(QFileInfo(path).absolutePath());
    QSaveFile file(path);
    if (!file.open(QIODevice::WriteOnly)) {
        if (error != nullptr)
            *error = file.errorString();
        return false;
    }
    file.write(QJsonDocument(root).toJson(QJsonDocument::Indented));
    if (!file.commit()) {
        if (error != nullptr)
            *error = file.errorString();
        return false;
    }
    return true;
}

bool ObjectGroup::load(const QString &name, ObjectGroup *group, QString *error,
                       const QString &directory) {
    if (group == nullptr) {
        if (error != nullptr)
            *error = QStringLiteral("No group to load into.");
        return false;
    }
    const QString path = filePathForName(name, directory);
    if (path.isEmpty()) {
        if (error != nullptr)
            *error = QStringLiteral("Invalid group name.");
        return false;
    }
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly)) {
        if (error != nullptr)
            *error = file.errorString();
        return false;
    }
    QJsonParseError parseError;
    const QJsonDocument document = QJsonDocument::fromJson(file.readAll(), &parseError);
    if (parseError.error != QJsonParseError::NoError || !document.isObject()) {
        if (error != nullptr)
            *error = parseError.error != QJsonParseError::NoError
                    ? parseError.errorString() : QStringLiteral("Not a group file.");
        return false;
    }
    const QJsonObject root = document.object();
    if (root.value("format").toString() != QStringLiteral("tsre.objectgroup")
            || root.value("version").toInt() != 1) {
        if (error != nullptr)
            *error = QStringLiteral("Unknown group file format.");
        return false;
    }
    const QJsonValue membersValue = root.value("members");
    if (!membersValue.isArray() || membersValue.toArray().isEmpty()) {
        if (error != nullptr)
            *error = QStringLiteral("The group has no members.");
        return false;
    }
    const QJsonArray memberArray = membersValue.toArray();
    QVector<Member> members;
    for (int i = 0; i < memberArray.size(); ++i) {
        if (!memberArray[i].isObject()) {
            if (error != nullptr)
                *error = QStringLiteral("Invalid group member.");
            return false;
        }
        const QJsonObject memberObject = memberArray[i].toObject();
        Member member = memberFromJson(memberObject);
        if (!isGroupableType(member.type) || member.fileName.isEmpty()) {
            if (error != nullptr)
                *error = QStringLiteral("Unsupported group member.");
            return false;
        }
        if (!memberObject.contains("position")
                || !readFloatArray(memberObject.value("position"), member.position, 3)
                || !memberObject.contains("qDirection")
                || !readFloatArray(memberObject.value("qDirection"), member.qDirection, 4)) {
            if (error != nullptr)
                *error = QStringLiteral("Invalid group member transform.");
            return false;
        }
        members.push_back(member);
    }
    group->name = sanitizeName(root.value("name").toString(sanitizeName(name)));
    if (group->name.isEmpty())
        group->name = sanitizeName(name);
    group->members = members;
    return true;
}

bool ObjectGroup::loadItem(const Ref::RefItem *item, ObjectGroup *group, QString *error,
                           const QString &directory) {
    if (!isGroupItem(item)) {
        if (error != nullptr)
            *error = QStringLiteral("The selected item is not a group.");
        return false;
    }
    QString name = sanitizeName(item->description);
    if (name.isEmpty() && !item->filename.isEmpty())
        name = sanitizeName(QFileInfo(item->filename.first()).completeBaseName());
    return load(name, group, error, directory);
}
