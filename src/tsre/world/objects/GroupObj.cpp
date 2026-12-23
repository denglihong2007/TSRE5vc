/*  This file is part of TSRE5.
 *
 *  TSRE5 - train sim game engine and MSTS/OR Editors. 
 *  Copyright (C) 2016 Piotr Gadecki <pgadecki@gmail.com>
 *
 *  Licensed under GNU General Public License 3.0 or later. 
 *
 *  See LICENSE.md or https://www.gnu.org/licenses/gpl.html
 */

#include <tsre/world/objects/GroupObj.h>
#include <tsre/math3d/GLMatrix.h>
#include <tsre/world/Route.h>
#include <cmath>

namespace {
void relativeOffset(const WorldObj* obj, int anchorX, int anchorZ,
                    const float anchorPos[3], float out[3]){
    out[0] = float(obj->x - anchorX) * 2048.0f + (obj->position[0] - anchorPos[0]);
    out[1] = obj->position[1] - anchorPos[1];
    out[2] = float(obj->y - anchorZ) * 2048.0f + (obj->position[2] - anchorPos[2]);
}
}

GroupObj::GroupObj() {
    this->typeID = WorldObj::groupobject;
    this->type = "groupobject";
}

GroupObj::GroupObj(const GroupObj& o) : WorldObj(o) {
    this->typeID = WorldObj::groupobject;
    this->type = "groupobject";
    this->objects.append(o.objects);
    this->selected = true;
    this->pivot.set = o.pivot.set;
    this->pivot.x = o.pivot.x;
    this->pivot.z = o.pivot.z;
    Vec3::copy(this->pivot.position, (float*)o.pivot.position);
    Vec3::copy(this->pivot.qDirection, (float*)o.pivot.qDirection);
}

WorldObj* GroupObj::clone(){
    return new GroupObj(*this);
}

GroupObj::~GroupObj() {
}

void GroupObj::fromNewObjects(GroupObj* objList, Route* route, int x, int z, float *p){
    this->unselect();
    objects.clear();
    float *q;
    WorldObj * wobj = NULL;
    
    pivot.set = objList->pivot.set;
    Vec3::copy(pivot.position, (float*)objList->pivot.position);
    Vec3::copy(pivot.qDirection, (float*)objList->pivot.qDirection);
    pivot.x = objList->pivot.x;
    pivot.z = objList->pivot.z;
    float tp[3];
    int tpx;
    int tpz;
    float tpos[3];
    int pid = -1;
    float oldQrot[4];
    float newQrot[4];
    Quat::fill(newQrot);
    if (pivot.set == -2 ) {
        Vec3::copy(tp, pivot.position);
        Quat::copy(oldQrot, pivot.qDirection);
        Quat::copy(newQrot, pivot.qDirection);
        tpx = pivot.x;
        tpz = pivot.z;
    } else {
        pid = pivot.set;
        if(pid < 0 ||pid >= objList->objects.size())
            pid = 0;
        Vec3::copy(tp, objList->objects[pid]->position);
        Quat::copy(oldQrot, objList->objects[pid]->qDirection);
        tpx = objList->objects[pid]->x;
        tpz = objList->objects[pid]->y;
        if(objList->objects[pid] != NULL){
            //Vec3::sub(tpos, tp, objList->objects[pid]->position);
            //Vec3::sub(tpos, p, tpos);
            q = Quat::create();
            Quat::copy(q, objList->objects[pid]->qDirection);
            wobj = route->placeObject(x, z, p, q, 0, objList->objects[pid]->getRefInfo());
            if(wobj != NULL){
                this->addObject(wobj);
                Vec3::add(tp, tp, Vec3::sub(tpos, p, wobj->position));
                tp[0] += (x-wobj->x)*2048;
                tp[2] += (z-wobj->y)*2048;
                Quat::copy(newQrot, wobj->qDirection);
            }
        }
    }
    float tQrot[4];
    Quat::invert(newQrot, newQrot);
    Quat::multiply(tQrot, oldQrot, newQrot);
    Quat::invert(tQrot, tQrot);
    
    for(int i = 0; i < objList->objects.size(); i++){
        if(i == pid) continue;
        if(objList->objects[i] != NULL){
            Vec3::sub(tpos, tp, objList->objects[i]->position);
            Vec3::transformQuat(tpos, tpos, tQrot);
            Vec3::sub(tpos, p, tpos);
            tpos[0] -= (tpx - objList->objects[i]->x)*2048;
            tpos[2] -= (tpz - objList->objects[i]->y)*2048;
            q = Quat::create();
            Quat::copy(q, objList->objects[i]->qDirection);
            Quat::multiply(q, q, tQrot);
            wobj = route->placeObject(x, z, tpos, q, 0, objList->objects[i]->getRefInfo());
            if(wobj != NULL)
                this->addObject(wobj);
        }
    }
    this->select();
}

void GroupObj::addObject(WorldObj* obj){
    if(obj == NULL)
        return;
    if(obj->typeObj != WorldObj::worldobj)
        return;
    if(obj->typeID == WorldObj::groupobject)
        return;
    if(!selected){
        objects.clear();
        selected = true;
        pivot.set = -1;
    }
    for(int i = 0; i < this->objects.size(); i++){
        if(this->objects[i] == obj){
            this->objects[i]->unselect();
            this->objects.remove(i);
            return;
        }
    }
    if(pivot.set == -1){
        Vec3::copy((float*)pivot.position,(float*)obj->position);
        Vec3::copy((float*)pivot.qDirection,(float*)obj->qDirection);
        pivot.set = this->objects.size();
        pivot.x = obj->x;
        pivot.z = obj->y;
    }
    this->objects.push_back(obj);
    obj->select();
}

void GroupObj::clear(){
    this->unselect();
    this->objects.clear();
    this->selected = false;
    this->pivot.set = -1;
    this->pivot.x = 0;
    this->pivot.z = 0;
    this->pivot.position[0] = 0;
    this->pivot.position[1] = 0;
    this->pivot.position[2] = 0;
    this->pivot.qDirection[0] = 0;
    this->pivot.qDirection[1] = 0;
    this->pivot.qDirection[2] = 0;
    this->pivot.qDirection[3] = 1;
}

bool GroupObj::select(){
    this->selected = true;
    for(int i = 0; i < this->objects.size(); i++){
        this->objects[i]->select();
    }
    return true;
}

bool GroupObj::select(int value){
    return select();
}

bool GroupObj::unselect(){
    this->selected = false;
    for(int i = 0; i < this->objects.size(); i++){
        this->objects[i]->unselect();
    }
    return false;
}

void GroupObj::setIndividualRotation(bool val){
    this->individualRotation = val;
}

bool GroupObj::isIndividualRotation(){
    return this->individualRotation;
}

unsigned int GroupObj::count(){
    return objects.size();
}

void GroupObj::applyAnchorTransform(Route* route, WorldObj* anchor, int oldAnchorX, int oldAnchorZ, float* oldAnchorPosition, float* oldAnchorQ){
    if(route == NULL || anchor == NULL)
        return;

    float tp[3];
    float tQrot[4];
    float newAnchorQ[4];
    Vec3::copy(tp, oldAnchorPosition);
    Quat::copy(newAnchorQ, anchor->qDirection);
    Quat::invert(newAnchorQ, newAnchorQ);
    Quat::multiply(tQrot, oldAnchorQ, newAnchorQ);
    Quat::invert(tQrot, tQrot);

    for(int i = 0; i < this->objects.size(); i++){
        WorldObj* obj = this->objects[i];
        if(obj == NULL || obj == anchor)
            continue;

        float tpos[3];
        float newQ[4];
        Vec3::sub(tpos, tp, obj->position);
        Vec3::transformQuat(tpos, tpos, tQrot);
        Vec3::sub(tpos, anchor->position, tpos);
        tpos[0] -= (oldAnchorX - obj->x)*2048;
        tpos[2] -= (oldAnchorZ - obj->y)*2048;
        Quat::copy(newQ, obj->qDirection);
        Quat::multiply(newQ, newQ, tQrot);

        obj->setPosition(anchor->x, anchor->y, tpos);
        obj->setQdirection(newQ);
        route->moveWorldObjToTile(anchor->x, anchor->y, obj);
        obj->setMartix();
        obj->setModified();
    }
}

float *GroupObj::getPosition(){
    if(pivot.set < 0)
        return (float*)pivot.position;
    else 
        return (float*)objects[pivot.set]->position;
}

float *GroupObj::getQuatRotation(){
    if(pivot.set < 0){
        return (float*)pivot.qDirection;
    }else {
        return (float*)objects[pivot.set]->qDirection;
    }
}

int GroupObj::getPositionX() const{
    if(pivot.set < 0)
        return pivot.x;
    if(pivot.set >= objects.size())
        return 0;
    return objects[pivot.set]->x;
}

int GroupObj::getPositionZ() const{
    if(pivot.set < 0)
        return pivot.z;
    if(pivot.set >= objects.size())
        return 0;
    return objects[pivot.set]->y;
}

void GroupObj::translate(float px, float py, float pz){
    for(int i = 0; i < this->objects.size(); i++){
        this->objects[i]->translate(px, py, pz);
    }
}

void GroupObj::randomTransform(Ref::RandomTransformation* transformation){
    for(int i = 0; i < this->objects.size(); i++){
        this->objects[i]->randomTransform(transformation);
    }
}

void GroupObj::rotate(float x, float y, float z){
    if(individualRotation){
        for(int i = 0; i < this->objects.size(); i++){
            this->objects[i]->rotate(x, y, z);
        }
    } else {
        if(objects.size() == 0)
            return;
        int anchorX = 0;
        int anchorZ = 0;
        float anchorPos[3];
        if (pivot.set == -2) {
            anchorX = pivot.x;
            anchorZ = pivot.z;
            Vec3::copy(anchorPos, pivot.position);
        } else {
            int pid = pivot.set;
            if(pid < 0 || pid >= objects.size())
                pid = 0;
            anchorX = objects[pid]->x;
            anchorZ = objects[pid]->y;
            Vec3::copy(anchorPos, objects[pid]->position);
        }
        float q[4];
        Quat::fill(q);
        if(y != 0) Quat::rotateY(q, q, y);
        if(x != 0) Quat::rotateX(q, q, x);
        if(z != 0) Quat::rotateZ(q, q, z);
        for(int i = 0; i < this->objects.size(); i++){
            WorldObj* obj = this->objects[i];
            if(obj == NULL)
                continue;
            float offset[3];
            float rotatedOffset[3];
            float newLocal[3];
            relativeOffset(obj, anchorX, anchorZ, anchorPos, offset);
            Vec3::transformQuat(rotatedOffset, offset, q);
            Vec3::add(newLocal, anchorPos, rotatedOffset);
            obj->rotate(-x, y, z);
            obj->setPosition(anchorX, anchorZ, newLocal);
            obj->setMartix();
        }
    }
}

void GroupObj::resize(float x, float y, float z){
    for(int i = 0; i < this->objects.size(); i++){
        this->objects[i]->resize(x, y, z);
    }
}

void GroupObj::setPosition(int x, int z, float* p){
    if(objects.size() == 0)
        return;
    int anchorX = 0;
    int anchorZ = 0;
    float anchorPos[3];
    if (pivot.set == -2) {
        anchorX = pivot.x;
        anchorZ = pivot.z;
        Vec3::copy(anchorPos, pivot.position);
    } else {
        int pid = pivot.set;
        if(pid < 0 || pid >= objects.size())
            pid = 0;
        anchorX = objects[pid]->x;
        anchorZ = objects[pid]->y;
        Vec3::copy(anchorPos, objects[pid]->position);
    }
    for(int i = 0; i < objects.size(); i++){
        WorldObj* obj = objects[i];
        if(obj == NULL)
            continue;
        float offset[3];
        float targetLocal[3];
        relativeOffset(obj, anchorX, anchorZ, anchorPos, offset);
        Vec3::add(targetLocal, p, offset);
        obj->setPosition(x, z, targetLocal);
    }
    if (pivot.set == -2) {
        pivot.x = x;
        pivot.z = z;
        Vec3::copy(pivot.position, p);
    }
}

void GroupObj::setPositionYValue(float val){
    qDebug() << "val" << val;
    for(int i = 0; i < objects.size(); i++){
        objects[i]->translate(0, val-objects[i]->position[1], 0);
    }
}

void GroupObj::setPosition(float* p){
    if(objects.size() == 0)
        return;
    int anchorX = 0;
    int anchorZ = 0;
    float anchorPos[3];
    if (pivot.set == -2) {
        anchorX = pivot.x;
        anchorZ = pivot.z;
        Vec3::copy(anchorPos, pivot.position);
    } else {
        int pid = pivot.set;
        if(pid < 0 || pid >= objects.size())
            pid = 0;
        anchorX = objects[pid]->x;
        anchorZ = objects[pid]->y;
        Vec3::copy(anchorPos, objects[pid]->position);
    }
    for(int i = 0; i < objects.size(); i++){
        WorldObj* obj = objects[i];
        if(obj == NULL)
            continue;
        float offset[3];
        float targetLocal[3];
        relativeOffset(obj, anchorX, anchorZ, anchorPos, offset);
        Vec3::add(targetLocal, p, offset);
        obj->setPosition(anchorX, anchorZ, targetLocal);
    }
    if (pivot.set == -2)
        Vec3::copy(pivot.position, p);
}

void GroupObj::setNewQdirection(){
    float q[4];
    Quat::fill(q);
    setQdirection(q);
    
    //for(int i = 0; i < this->objects.size(); i++){
    //    this->objects[i]->setNewQdirection();
    //}
}

void GroupObj::setQdirection(float* q){
    if(individualRotation){
        for(int i = 0; i < this->objects.size(); i++){
            this->objects[i]->setQdirection(q);
        }
    } else {
        if(objects.size() == 0)
            return;
        int anchorX = 0;
        int anchorZ = 0;
        float anchorPos[3];
        float oldAnchorQ[4];
        if (pivot.set == -2) {
            anchorX = pivot.x;
            anchorZ = pivot.z;
            Vec3::copy(anchorPos, pivot.position);
            Quat::copy(oldAnchorQ, pivot.qDirection);
            Quat::copy(pivot.qDirection, q);
        } else {
            int pid = pivot.set;
            if(pid < 0 || pid >= objects.size())
                pid = 0;
            anchorX = objects[pid]->x;
            anchorZ = objects[pid]->y;
            Vec3::copy(anchorPos, objects[pid]->position);
            Quat::copy(oldAnchorQ, objects[pid]->qDirection);
        }
        float inverseOldQ[4];
        float deltaQ[4];
        Quat::invert(inverseOldQ, oldAnchorQ);
        Quat::multiply(deltaQ, q, inverseOldQ);
        for(int i = 0; i < this->objects.size(); i++){
            WorldObj* obj = this->objects[i];
            if(obj == NULL)
                continue;
            float offset[3];
            float rotatedOffset[3];
            float targetLocal[3];
            float newQ[4];
            relativeOffset(obj, anchorX, anchorZ, anchorPos, offset);
            Vec3::transformQuat(rotatedOffset, offset, deltaQ);
            Vec3::add(targetLocal, anchorPos, rotatedOffset);
            Quat::multiply(newQ, deltaQ, obj->qDirection);
            obj->setPosition(anchorX, anchorZ, targetLocal);
            obj->setQdirection(newQ);
            obj->setMartix();
            obj->setModified();
        }
    }
}

void GroupObj::initPQ(float* p, float* q){
    for(int i = 0; i < this->objects.size(); i++){
        this->objects[i]->initPQ(p, q);
    }
}

void GroupObj::setMartix(){
    for(int i = 0; i < this->objects.size(); i++){
        this->objects[i]->setMartix();
    }
}

void GroupObj::adjustPositionToTerrain(){
    for(int i = 0; i < this->objects.size(); i++){
        this->objects[i]->adjustPositionToTerrain();
    }
}

void GroupObj::adjustRotationToTerrain(){
    for(int i = 0; i < this->objects.size(); i++){
        this->objects[i]->adjustRotationToTerrain();
    }
}

int GroupObj::getDefaultDetailLevel(){
    if(this->objects.size() > 0)
        return this->objects[0]->getDefaultDetailLevel();
    return 0;
}

int GroupObj::getCustomDetailLevel(){
    if(this->objects.size() > 0)
        return this->objects[0]->getCustomDetailLevel();
    return 0;
}

int GroupObj::getCurrentDetailLevel(){
    if(this->objects.size() > 0)
        return this->objects[0]->getCurrentDetailLevel();
    return 0;
}

void GroupObj::setCustomDetailLevel(int val){
    for(int i = 0; i < this->objects.size(); i++){
        this->objects[i]->setCustomDetailLevel(val);
    }
}

bool GroupObj::customDetailLevelEnabled(){
    if(this->objects.size() > 0)
        return this->objects[0]->customDetailLevelEnabled();
    return false;
}

bool GroupObj::isAnimated(){
    if(this->objects.size() > 0)
        return this->objects[0]->isAnimated();
    return false;
}

bool GroupObj::isTerrainObj(){
    if(this->objects.size() > 0)
        return this->objects[0]->isTerrainObj();
    return false;
}

WorldObj::ShadowType GroupObj::getShadowType(){
    if(this->objects.size() > 0)
        return this->objects[0]->getShadowType();
    return WorldObj::ShadowNone;
}

void GroupObj::setAnimated(bool val){
    for(int i = 0; i < this->objects.size(); i++){
        this->objects[i]->setAnimated(val);
    }
}

void GroupObj::setTerrainObj(bool val){
    for(int i = 0; i < this->objects.size(); i++){
        this->objects[i]->setTerrainObj(val);
    }
}

void GroupObj::setShadowType(WorldObj::ShadowType val){
    for(int i = 0; i < this->objects.size(); i++){
        this->objects[i]->setShadowType(val);
    }
}
