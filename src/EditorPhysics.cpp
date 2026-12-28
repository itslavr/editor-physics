#include "EditorPhysics.hpp"
#include <Geode/ui/BasedButtonSprite.hpp>
#include <cmath>
#include <algorithm>

void EditorPhysics::loadSettings() {
	m_settings.gravity = Mod::get()->getSettingValue<float>("world-gravity");
	m_settings.timeStep = 1.0f / Mod::get()->getSettingValue<int64_t>("physics-refresh-rate");

	m_settings.friction = Mod::get()->getSettingValue<float>("friction");
	m_settings.restitution = Mod::get()->getSettingValue<float>("restitution");
	m_settings.linearDamping = Mod::get()->getSettingValue<float>("linear-damping");
	m_settings.angularDamping = Mod::get()->getSettingValue<float>("angular-damping");

	m_settings.enableRandImpulse = Mod::get()->getSettingValue<bool>("enable-random-impulse");
	m_settings.randImpulseBase = Mod::get()->getSettingValue<float>("random-impulse-base");
	m_settings.randImpulseSpread = Mod::get()->getSettingValue<float>("random-impulse-spread");

	m_settings.editorBtnPos = Mod::get()->getSettingValue<std::string>("editor-button-position");
}

void EditorPhysics::cleanMaps() {
	m_dynamicBodies.clear();
	m_dynamicMap.clear();
	m_tracks.clear();
	m_isRecording = false;
	m_stepCount = 0;
	m_tickCount = 0;
}

bool EditorPhysics::isObjTypeSupported(GameObject* obj) {
	switch (obj->getType()) {
		case GameObjectType::Solid:
			return true;
		case GameObjectType::Hazard:
			return true;
		case GameObjectType::Slope:
			return true;
		default:
			return false;
	}
}

b2Body* EditorPhysics::createBodyForObj(GameObject* obj, PhysicsObjectType type) {
	auto position = obj->getPosition() / PTM_RATIO;
	if(position.y <= groundHeight) return nullptr;

	auto objType = obj->getType();
	auto objID = obj->m_objectID;
	bool isRotatable = false;

	auto contentSize = obj->getScaledContentSize() / PTM_RATIO;
	auto width = contentSize.width - collisionOffset;
	auto height = contentSize.height - collisionOffset;

	b2PolygonShape polygonShape;
	b2CircleShape circleShape;
	b2Shape* chosenShape = nullptr;

	switch (objType) {
		case GameObjectType::Solid: {
			polygonShape.SetAsBox(std::abs(width) / 2.0f, std::abs(height) / 2.0f);
			chosenShape = &polygonShape;
			break;
		}
		case GameObjectType::Hazard: {
			isRotatable = true;
			if(SPIKE_IDS.contains(objID)) {
				b2Vec2 verticles[3];
				verticles[0].Set(-width / 2.0f, -height / 2.0f);
				verticles[1].Set(width / 2.0f, -height / 2.0f);
				verticles[2].Set(0.0f, height / 2.0f);
				polygonShape.Set(verticles, 3);
				chosenShape = &polygonShape;
				break;
			} else if (CIRCLE_IDS.contains(objID)) {
				auto radius = std::max(width, height) / 2.0f; // we don't have ellipse in box2d
				circleShape.m_radius = radius;
				chosenShape = &circleShape;
				break;
			} else if(RECT_IDS.contains(objID)) {
				polygonShape.SetAsBox(std::abs(width) / 2.0f, std::abs(height) / 2.0f);
				chosenShape = &polygonShape;
				break;
			}
			break;
		}
		case GameObjectType::Slope: {
			if(SLOPE_EXCLUDE_IDS.contains(objID)) break;
			b2Vec2 verticles[3];
			verticles[0].Set(-width / 2.0f, -height / 2.0f);
			verticles[1].Set(width / 2.0f, -height / 2.0f);
			verticles[2].Set(width / 2.0f, height / 2.0f);
			polygonShape.Set(verticles, 3);
			chosenShape = &polygonShape;
			break;
		}
		default: {
			return nullptr;
		}
	}

	if(!chosenShape) return nullptr;

	bool isDynamic = (type == PhysicsObjectType::DynamicObject);
	auto rotation = obj->getRotation();

	b2BodyDef bodyDef;
	bodyDef.type = isDynamic ? b2_dynamicBody : b2_staticBody;
	bodyDef.position.Set(position.x, position.y);
	bodyDef.fixedRotation = !isRotatable;
	bodyDef.angle = -rotation * (b2_pi / 180.0f);

	b2FixtureDef fixtureDef;
	fixtureDef.density = isDynamic ? 1.0f : 0.0f;
	fixtureDef.shape = chosenShape;
	if(isDynamic) {
		fixtureDef.friction = m_settings.friction;
		fixtureDef.restitution = m_settings.restitution;
		bodyDef.linearDamping = m_settings.linearDamping;
		bodyDef.angularDamping = m_settings.angularDamping;
	} else {
		fixtureDef.friction = staticObjectFriction;
		fixtureDef.restitution = staticObjectRestitution;
	}

	bodyDef.userData.pointer = reinterpret_cast<uintptr_t>(obj);
	b2Body* body = m_world->CreateBody(&bodyDef);
	body->CreateFixture(&fixtureDef);

	return body;
}

void EditorPhysics::applyPhysics() {
	if(!m_world || m_isSimulating || m_isPaused) return;

	auto editorLayer = LevelEditorLayer::get();
	if(!editorLayer) return;

	if(editorLayer->m_playbackMode == PlaybackMode::Playing || editorLayer->m_playbackMode == PlaybackMode::Paused) return;

	auto editorUI = EditorUI::get();
	if(!editorUI) return;

	CCArrayExt<GameObject*> allObjects = editorLayer->m_objects;
	if(allObjects.empty()) return;

	CCArrayExt<GameObject*> selectedObjects = editorUI->getSelectedObjects();
	if(selectedObjects.empty()) return;

	std::unordered_set<GameObject*> selectedSet;
	for(auto obj : selectedObjects) {
		if(obj) selectedSet.insert(obj);
	}

	std::uniform_real_distribution<float> spreadDist(0.0f, m_settings.randImpulseSpread);
	std::uniform_real_distribution<float> angleDist(0.0f, 2.0f * b2_pi);

	bool simulationWillStart = false;

	for(auto obj : selectedObjects) {
		if(!obj || !isObjTypeSupported(obj)) continue;

		if(auto body = createBodyForObj(obj, PhysicsObjectType::DynamicObject)) {
			if(m_settings.enableRandImpulse) {
				float totalForce = m_settings.randImpulseBase + spreadDist(m_random);
				float randAngle = angleDist(m_random);
				body->SetLinearVelocity(b2Vec2(
					totalForce * std::cos(randAngle),
					totalForce * std::sin(randAngle)
				));
			}
			m_dynamicBodies.push_back(body);
			m_dynamicMap[obj] = body;
			if(m_isRecording) {
				m_tracks.push_back({obj, obj->getPosition(), obj->getRotation(), {{0, obj->getPosition(), obj->getRotation()}}});
			}
			obj->activateObject();
			simulationWillStart = true;
		}
	}

	for(auto obj : allObjects) {
		if(!obj || selectedSet.contains(obj) || !isObjTypeSupported(obj)) continue;

		createBodyForObj(obj, PhysicsObjectType::StaticObject);
	}

	if(simulationWillStart) {
		disableEditorButtons();
		editorUI->deactivateRotationControl();
		editorUI->deactivateScaleControl();
		editorUI->deactivateTransformControl();
		editorLayer->m_undoObjects->addObject(editorUI->createUndoObject(UndoCommand::Transform, true));
		setBtnSprite(true);
		startSchedule();
	}
}

void EditorPhysics::startSchedule() {
	if(m_isSimulating) return;
	m_isSimulating = true;
	CCScheduler::get()->scheduleSelector(
		schedule_selector(EditorPhysics::update),
		this,
		0,
		false
	);
}

void EditorPhysics::stopSchedule() {
	if(!m_isSimulating) return;
	CCScheduler::get()->unscheduleSelector(
		schedule_selector(EditorPhysics::update),
		this
	);
	m_isSimulating = false;
}

void EditorPhysics::update(float dt) {
	if(!m_world || m_dynamicBodies.empty()) {
		stopSchedule();
		return;
	}

	bool physicsCalculated = false;
	m_timeAccumulator += dt;
	while(m_timeAccumulator >= m_settings.timeStep) {
		m_world->Step(m_settings.timeStep, 8, 3);
		m_timeAccumulator -= m_settings.timeStep;
		physicsCalculated = true;

		if(m_isRecording) {
			m_stepCount++;
			// sample by simulated time, so FPS does not affect the result
			int rate = static_cast<int>(std::lround(1.0f / m_settings.timeStep));
			if(m_stepCount * KEYFRAMES_PER_SECOND >= (m_tickCount + 1) * rate) {
				m_tickCount++;
				recordSample();
				if(m_tickCount >= MAX_TICKS) break;
			}
		}
	}

	if(!physicsCalculated) return;

	bool isBodyAwake = false;
	for(const auto body : m_dynamicBodies) {
		auto object = reinterpret_cast<GameObject*>(body->GetUserData().pointer);
		if(!object || !body) continue;

		if(body->IsAwake()) isBodyAwake = true;

		auto pos = body->GetPosition();
		auto angle = body->GetAngle();

		object->setPosition({pos.x * PTM_RATIO, pos.y * PTM_RATIO});
		object->setRotation(-angle * (180.0f / b2_pi));
	}

	if(!isBodyAwake || (m_isRecording && m_tickCount >= MAX_TICKS)) stopPhysics();
}

void EditorPhysics::recordSample() {
	for(auto& track : m_tracks) {
		auto it = m_dynamicMap.find(track.object);
		if(it == m_dynamicMap.end()) continue;

		auto pos = it->second->GetPosition();
		track.samples.push_back({
			m_tickCount,
			{pos.x * PTM_RATIO, pos.y * PTM_RATIO},
			-it->second->GetAngle() * (180.0f / b2_pi)
		});
	}
}

void EditorPhysics::createKeyframes() {
	auto editorLayer = LevelEditorLayer::get();
	if(!editorLayer) return;

	// find unused keyframe chain and group IDs
	int lastChain = 0;
	std::unordered_set<int> usedGroups;
	CCArrayExt<GameObject*> allObjects = editorLayer->m_objects;
	for(auto obj : allObjects) {
		if(!obj) continue;
		if(obj->m_objectID == KEYFRAME_OBJECT_ID) {
			lastChain = std::max(lastChain, static_cast<KeyframeGameObject*>(obj)->m_keyframeGroup);
		}
		// groups that existing triggers point at are taken too
		if(auto trigger = typeinfo_cast<EffectGameObject*>(obj)) {
			usedGroups.insert(trigger->m_targetGroupID);
			usedGroups.insert(trigger->m_centerGroupID);
		}
		if(obj->m_groups) {
			for(int i = 0; i < obj->m_groupCount; i++) usedGroups.insert(obj->m_groups->at(i));
		}
	}

	auto samePose = [](PoseSample const& a, PoseSample const& b) {
		return a.position.getDistance(b.position) < 0.05f && std::abs(a.rotation - b.rotation) < 0.1f;
	};

	auto takeFreeGroup = [&usedGroups](int& next) {
		while(usedGroups.contains(next)) next++;
		usedGroups.insert(next);
		return next;
	};

	// all triggers share one X so the animations start together, stacked above the motion
	float triggerX = 0.0f;
	float triggerY = 0.0f;
	bool hasBounds = false;
	for(auto const& track : m_tracks) {
		for(auto const& sample : track.samples) {
			triggerY = hasBounds ? std::max(triggerY, sample.position.y) : sample.position.y;
			triggerX = hasBounds ? std::min(triggerX, sample.position.x) : sample.position.x;
			hasBounds = true;
		}
	}
	triggerY += 60.0f;

	std::string result;
	std::vector<std::pair<int, int>> links; // chain and index of every keyframe, in string order
	int groupID = 1;

	for(auto const& track : m_tracks) {
		auto const& samples = track.samples;
		if(samples.size() < 2) continue;

		// drop the still tail
		size_t end = samples.size();
		while(end > 1 && samePose(samples[end - 1], samples[end - 2])) end--;
		if(end < 2) continue; // the object never moved

		// inside a pause keep only its first and last frames
		std::vector<PoseSample> kept{samples[0]};
		for(size_t i = 1; i < end; i++) {
			if(i + 1 < end && samePose(kept.back(), samples[i]) && samePose(samples[i], samples[i + 1])) continue;
			kept.push_back(samples[i]);
		}

		// the object needs a free slot for its own group (10 groups per object at most)
		if(track.object->m_groupCount >= 10) continue;
		int objectGroup = takeFreeGroup(groupID);
		int animationGroup = takeFreeGroup(groupID);
		lastChain++;

		if(track.object->addToGroup(objectGroup) == 1) {
			editorLayer->addToGroup(track.object, objectGroup, false);
		}

		for(size_t i = 0; i < kept.size(); i++) {
			// temporary object, only used to build a valid save string
			auto keyframe = static_cast<KeyframeGameObject*>(GameObject::createWithKey(KEYFRAME_OBJECT_ID));
			if(!keyframe) return;

			keyframe->setPosition(kept[i].position);
			keyframe->setRotation(kept[i].rotation);
			keyframe->m_keyframeGroup = lastChain;
			keyframe->m_keyframeIndex = static_cast<int>(i);
			int ticks = i + 1 < kept.size() ? kept[i + 1].tick - kept[i].tick : 1;
			keyframe->m_duration = static_cast<float>(ticks) / KEYFRAMES_PER_SECOND;
			keyframe->addToGroup(animationGroup);

			result += std::string(keyframe->getSaveString(editorLayer));
			result += ';';
			links.emplace_back(lastChain, static_cast<int>(i));
		}

		auto trigger = static_cast<KeyframeAnimTriggerObject*>(GameObject::createWithKey(KEYFRAME_TRIGGER_ID));
		if(!trigger) return;

		trigger->setPosition({triggerX, triggerY});
		triggerY += 30.0f;
		trigger->m_targetGroupID = objectGroup;
		trigger->m_animationID = animationGroup;
		trigger->m_timeMod = 1.0f;
		trigger->m_positionXMod = 1.0f;
		trigger->m_positionYMod = 1.0f;
		trigger->m_rotationMod = 1.0f;
		trigger->m_scaleXMod = 1.0f;
		trigger->m_scaleYMod = 1.0f;

		result += std::string(trigger->getSaveString(editorLayer));
		result += ';';
	}

	// create the keyframes through the game's parser
	if(result.empty()) return;

	auto created = editorLayer->createObjectsFromString(result, false, false);
	if(!created) return;

	// the parser alone does not put keyframes into their chains, so register them explicitly
	CCArrayExt<GameObject*> createdObjects = created;
	size_t next = 0;
	for(auto obj : createdObjects) {
		if(!obj || obj->m_objectID != KEYFRAME_OBJECT_ID || next >= links.size()) continue;
		auto keyframe = static_cast<KeyframeGameObject*>(obj);
		keyframe->m_keyframeGroup = links[next].first;
		keyframe->m_keyframeIndex = links[next].second;
		editorLayer->addKeyframe(keyframe);
		next++;
	}
	editorLayer->updateKeyframeObjects();
}

void EditorPhysics::setRecordBtn(CCMenuItemSpriteExtra* btn) {
	m_recordBtn = btn;
}

void EditorPhysics::toggleRecording() {
	if(m_isSimulating) {
		stopPhysics();
		return;
	}
	m_isRecording = true;
	applyPhysics();
	if(!m_isSimulating) cleanMaps(); // nothing to simulate
	else if(m_recordBtn) {
		m_recordBtn->setSprite(CircleButtonSprite::createWithSprite("stop-physics.png"_spr, 1.f, CircleBaseColor::Cyan, CircleBaseSize::Small));
	}
}

void EditorPhysics::setBtnSprite(bool isRunning) {
	if(!isRunning && m_recordBtn) {
		m_recordBtn->setSprite(CircleButtonSprite::createWithSprite("start-physics.png"_spr, 1.f, CircleBaseColor::Pink, CircleBaseSize::Small));
	}

	// while recording, only the record button shows the running state
	if(!m_togglePhysicsBtn || (isRunning && m_isRecording)) return;

	if(isRunning) {
		m_togglePhysicsBtn->setSprite(CircleButtonSprite::createWithSprite("stop-physics.png"_spr, 1.f, CircleBaseColor::Cyan, CircleBaseSize::Small));
	} else {
		m_togglePhysicsBtn->setSprite(CircleButtonSprite::createWithSprite("start-physics.png"_spr, 1.f, CircleBaseColor::Green, CircleBaseSize::Small));
	}
}

void EditorPhysics::cleanWorld() {
	if(m_world) {
		delete m_world;
		m_world = nullptr;
	}
}

void EditorPhysics::initWorld() {
	b2Vec2 gravity(0.0f, -m_settings.gravity);
	m_world = new b2World(gravity);

	b2BodyDef groundBodyDef;
	auto groundBody = m_world->CreateBody(&groundBodyDef);

	b2PolygonShape groundBox;
	groundBox.SetAsBox(99999.0f, 1.0f, b2Vec2(0.0f, groundHeight - 1.0f), 0.0f);

	b2FixtureDef groundFixtureDef;
	groundFixtureDef.density = 0.0f;
	groundFixtureDef.shape = &groundBox;
	groundFixtureDef.friction = staticObjectFriction;
	groundFixtureDef.restitution = staticObjectRestitution;
	groundBody->CreateFixture(&groundFixtureDef);
}

EditorPhysics* EditorPhysics::get() {
	if(!s_instance && LevelEditorLayer::get() != nullptr) {
		s_instance = new EditorPhysics();
	}
	return s_instance;
}

void EditorPhysics::setToggleBtn(CCMenuItemSpriteExtra* btn) {
	m_togglePhysicsBtn = btn;
}

void EditorPhysics::togglePhysics() {
	if(!m_isSimulating) {
		applyPhysics();
	} else {
		stopPhysics();
	}
}

void EditorPhysics::stopPhysics() {
	stopSchedule();
	m_timeAccumulator = 0.0f;

	// put recorded objects back, so the animation starts from their initial pose
	for(auto const& track : m_tracks) {
		track.object->setPosition(track.startPosition);
		track.object->setRotation(track.startRotation);
	}

	if(auto editorLayer = LevelEditorLayer::get()) {
		if(auto editorUI = EditorUI::get()) {
			CCArrayExt<GameObject*> allObjects = editorLayer->m_objects;
			if(!allObjects.empty()) {
				std::unordered_set<GameObject*> allSet;
				for(auto obj : allObjects) {
					if(obj) allSet.insert(obj);
				}

				for(const auto& [object, body] : m_dynamicMap) {
					if(!object) continue;
					if(allSet.contains(object)) editorUI->moveObject(object, {0, 0});
				}
			}

			editorUI->updateButtons();
		}
	}

	if(m_isRecording) createKeyframes();

	cleanMaps();
	cleanWorld();
	initWorld();
	setBtnSprite(false);
}

bool EditorPhysics::isSimulating() {
	return m_isSimulating;
}

bool EditorPhysics::isObjectSimulating(GameObject* obj) {
	return m_dynamicMap.contains(obj);
}

void EditorPhysics::disableEditorButtons() {
	if(auto editorUI = EditorUI::get()) {
		if(auto menu = editorUI->getChildByID("undo-menu")) {
			for(const char* btnID : {"undo-button", "redo-button", "delete-trash-button"}) {
				if(auto btn = typeinfo_cast<CCMenuItemSpriteExtra*>(menu->getChildByID(btnID))) {
					btn->setColor(ccColor3B(166, 166, 166));
					btn->setOpacity(175);
					btn->m_animationEnabled = false;
				}
			}
		}
		if(auto menu = editorUI->getChildByID("editor-buttons-menu")) {
			for(const char* btnID : {"paste-button", "copy-paste-button"}) {
				if(auto btn = typeinfo_cast<CCMenuItemSpriteExtra*>(menu->getChildByID(btnID))) {
					btn->setColor(ccColor3B(166, 166, 166));
					btn->setOpacity(175);
					btn->m_animationEnabled = false;
				}
			}
		}
	}
}

void EditorPhysics::setPaused(bool paused) {
	m_isPaused = paused;
}