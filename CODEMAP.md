# CODEMAP — dosya haritası (OTOMATİK ÜRETİLİR: `bash tools/gen_codemap.sh > CODEMAP.md`)

Her satır: `modül (satır sayısı)` — görev; sonra `ad:satır` biçiminde üst düzey tanımlar (.cpp/.kt'den fonksiyonlar, .h'den sınıflar). Satır numarası için `grep -n` ile doğrula. Görevler `tools/codemap_roles.txt`'te.


## cpp
- **ShapeBox** (792) — Veri sahibi (shapes, points, bodies, kısıt listeleri, geri-al durumu) + ince cephe; mantık modüllere delege · [ShapeBox:26] create_point:38 create_line:42 create_arc:46 create_ring:51 create_rect:55 create_polygon:59 create_ellipse:63 reloadGPU:67 findShapeAt:71 findShapeNearestBody:75 deleteSelected:79 toggleConstructionSelected:83 setShowConstruction:87 selectInBox:95 translateSelectedBy:99 clearAllSelections:103 clearSelectionsExcept:107 isDerivedIntersectionPoint:111 promoteDerivedPoint:115 hasAnyConstraintReferencing:119 getSelectedShapeInfo:123 clear:127 save:133 load:137 pushState:151 undo:158 redo:163 consumeConstraintWarning:168 trimAt:178 extendAt:188 restoreSceneFrom:196 releaseConstraintsForEndpointMove:206 runCornerToolGuarded:217 runCornerToolGuardedFn:237 filletAt:242 chamferAt:249 offsetAt:256 mirrorAt:260 mirrorProfileAt:264 arrayAt:268 …(+50)
- **native-lib** (900) — JNI köprüsü (Kotlin ↔ C++): çizim, kısıt, diyalog, dosya · requestFrame:53 getShapeBox:77

## constraints
- **ConstraintList** (285) — Kısıtlama listesi paneli verisi · [ConstraintList:29] shapeName:13 gripName:30 shapeGrip:43 gripLabel:50 axisName:54 num:63 typeInfo:74 labelFor:95 labelForGroup:141 sanitize:158 describe:163 setHidden:182 …(+3)
- **ConstraintTypes** (180) — GeometricConstraintType / CoincidentMasterCategory enum'ları, GeometricConstraint, CoincidentGroup · [IntersectionRecord:8 CoincidentMasterCategory:14 GeometricConstraintType:17 GeometricConstraint:43 CoincidentGroup:163] 
- **ConstraintVisibility** (51) — Kısıt / ölçü simgesi görünür mü: oto gizle, hepsini gizle / göster, tek göz · [Mode:18] 

## constraints/solver
- **ConstraintResiduals** (890) — ★ Kısıt DENKLEMLERİ (evalResiduals, readGripXY) — yeni kısıt tipi denklemi buraya · axisReference:21 groupLinksEnd:39 pointOnShapeLinksEnd:58 linePivotIsStart:67 isTJoint:81 evalResiduals:86
- **ConstraintSolver** (3730) — Alt-graf, DOF kanalları, LM iterasyonu, commit/ret, recalculateAll, tam kısıtlılık bayrakları · [ConstraintSystem:15 ConstraintSolver:106] isCircleLike:21 channelCountFor:26 liveChannel:68 frozenLineLen:96 gripChannels:102 readChannel:121 readGripXY:132 collectSubgraph:165 isDragChannelFixed:201 buildUnknownVector:228 snapshotSubgraph:378 restoreSubgraph:387 collectSlotPairs:425 choleskySolve:479 solveLinearSystemN:512 conjugateGradientSolve:548 buildJacobianColoring:618 clampCircleChannels:686 solveConstraints:695 commitConstraintSystem:967 subgraphSpan:1038 polishNearTangentLineArcJoints:1050 lineArcJointCandidates:1141 measureLineArcJointSide:1168 moveLineArcJointToSide:1194 lineArcJointsOffSide:1235 recordLineArcJointSides:1253 recordJointSides:1272 recordJointSidesAfterDrag:1289 settleLineArcJointSides:1299 nearTangentGapMsg:1317 snapshotSubgraphPublic:1332 restoreSubgraphPublic:1333 settleNearTangentJoints:1334 solveConsistentOrReject:1374 hardResidualL2:1395 gaussNewtonPolish:1402 solveAndCommitOrReject:1560 subgraphSpan:1748 shapesSpan:1749 …(+30)
- **DragSolver** (1467) — İki katmanlı sürükleme çözücüsü (solveFrame), SS_DRAGSTATS sayaçları · [DragSolver:29] stats:20 resetStats:21 clampChannels:26 sparseJacobian:192 solvePhase:247 runPhase:551 objectiveAt:572 flog:587 flogOn:588 restoreRotationLoss:619 solveFrame:702

## constraints/types
- **AngleConstraint** (785) — Açı kısıtı: ekleme, doğrulama, yön, menteşe (pivot) · [AngleConstraint:9] isAngleLocked:16 rotationNeededForValue:31 pickLeastMotionValue:46 nearEndIsEnd:64 awayVector:75 pivotAwayVector:80 nearEnds:85 signedAngleFromEndsDeg:90 lineLineAngleFromEndsDeg:99 axisHingeByPin:110 currentLineAxisAngleDeg:121 findLineAngle:138 wrap360:147 angleTarget:158 addAxisAngleFromUser:187 proposedAngleDeg:197 currentLineLineAngleDeg:205 linesFormNoCorner:209 displayLineLineAngleDeg:229 angleText:234 editPolarStepAngle:248 addAngleFromUser:336 addLineLineAngleDeferred:450 arcEndIsBound:470 addAngle:493
- **CoincidentConstraint** (755) — Çakışık gruplar, orijin/eksen pini, grip konumu, rootSide · [CoincidentConstraint:10] hasHardPositionPin:16 getFixedPointTarget:27 getGripPosition:36 getAllGripRefs:55 getAllGripPositions:85 hasAxisPinnedGrip:91 isBodyDragBlockedByPin:102 projectBodyDragOntoPinnedAxis:108 gripPinCategory:137 findGroupFor:144 coincidentCluster:154 addCoincident:167 linkCoincident:351 dropRedundantPointOnShape:415 weldTangentCorners:433 addCoincidentToAxis:477 removeConstraintsFor:647 removeCoincidentGroupAt:674
- **DimensionalConstraints** (780) — Uzunluk / Yarıçap / Mesafe / Sabit Nokta ekleme, ölçü düzenleme · [DimensionalConstraints:10] radiusConflictMsg:33 continuationTimeoutMsg:35 addWithContinuationOnce:39 addWithContinuation:81 retryWithChamfersRelaxed:96 stepToValue:176 addLength:235 addRadius:242 addEllipseAxis:305 addDistance:314 isRadiusLocked:328 lineEndIsFree:340 preStretchFreeEnd:349 solveWithMidpointPinned:365 carryAxisNeighbours:395 addLengthOnce:440 addRadiusOnce:485 isEllipseAxisLocked:513 addEllipseAxisOnce:521 addFixedPoint:548 addDistanceOnce:604
- **GeometricConstraints** (852) — Yatay / Dikey / Paralel / Eş Uzunluk / Teğet / Simetri vb. ekleme · [GeometricConstraints:8] getCircleData:13 setCircleRadius:26 setCircleCenter:32 hasGeometricConstraint:38 hasGeometricConstraintPair:45 removeGeometricConstraintAt:53 rotateLineAbout:69 rotateLineAboutMid:82 rotateThenSolveOrReject:87 approachAxisDirection:106 addHorizontal:136 addVertical:164 solveGuardedOrReject:209 solvePairOrReject:227 rotateToParallelAbout:252 rotateToParallel:257 rotateToParallelAtStart:258 rotateToParallelAtEnd:259 addParallel:261 isRadiusShape:293 addEqualLength:298 addEqualRadius:318 addConcentric:334 addSymmetric:356 subgraphSpanOf:504 maxChannelShift:540 tangentPeerPairs:604 peerDistances:613 collapsedPeerPairs:626 translateToTangent:649 addTangent:702
- **PointOnShapeConstraint** (221) — Nokta Şekil Üzerinde kısıtı · [PointOnShapeConstraint:8] addPointOnShape:11

## core
- **AimTarget** (123) — Parmak modu: artının altındaki şey; araçların arama yollarını kullanır, sahneye dokunmaz · aimTarget:11
- **GLES_Renderer** (2415) — Kamera/GL döngüsü, handleTouch yönlendirmesi, mod yönetimi, ölçü/sabit-nokta/döndür-ölçekle diyalog köprüsü · [DrawMode:23 GLESRenderer:57] onSurfaceCreated:54 setupAxes:80 drawAxes:84 drawBoxSelectPreview:92 onSurfaceChanged:135 zoomToFit:160 setBottomInset:209 resetView:217 getRulerView:225 updateViewMatrix:237 screenToWorld:243 handleTouch:252 aimTouch:469 aimSelect:497 dragSelection:511 getSelectionBox:540 isTouchOnEmptyCanvas:562 isDraggingGrip:566 cancelActiveGesture:574 isIdleForRecording:582 deselectAll:618 handleZoom:626 setMode:636 onSceneReplaced:699 setDrawShape:761 setPolygonSides:766 consumeConstraintWarning:771 hasPendingDimensionRequest:778 getPendingDimensionDefaultValue:783 getPendingDimensionTitle:788 isPendingScaleRequest:818 isPendingRotateRequest:823 applyRotateValue:830 applyScaleValue:839 updateDialogHighlight:850 applyDimensionValue:880 cancelDimensionRequest:888 hasPendingFixedPointRequest:911 getPendingFixedPointDefaultX:916 getPendingFixedPointDefaultY:921 …(+20)
- **ModeDispatcher** (1680) — Dokunma modu işleyicileri (kısıt, ölçü, düzenleme araçları) + processPendingUpdates · [AimTarget:12 ModeDispatcher:22] findNearestGripSkippingBodies:37 overlapInfo:80 cycleOverlappingPick:86 announceOverlap:101 preferOverlapping:109 findNearestBodyHit:121 handleBoxSelectMode:157 handleIntersectionMode:185 translateConstructionPolygonWith:234 processPendingUpdates:252 handleCoincidentMode:426 handleGeometricConstraintMode:599 handlePairConstraintMode:614 handleFixedPointMode:661 handleDimensionShapeMode:685 handleDimensionPairMode:723 handleLengthMode:804 handleAngleMode:899 resolveTrimTarget:974 handleTrimMode:980 resolveExtendTarget:1009 handleExtendMode:1017 handleFilletMode:1047 handleChamferMode:1095 handleOffsetMode:1136 handleSymmetricMode:1165 handleMirrorMode:1250 handleArrayMode:1314 isBodyPart:1355 handleRotateMode:1363 handleScaleMode:1420 handlePointOnShapeMode:1482 findConstraintAt:1518 handleDeleteConstraintMode:1601
- **SceneLock** (28) — Sahne kilidi (render / dokunma iş parçacığı eşgüdümü)

## drawing
- **DrawingManager** (546) — Aktif çizim aracını tutan orkestratör · [TouchEvent:21 DrawingManager:26] setDrawShape:18 setPolygonSides:56 refreshSnapTargets:61 handleDrawTouch:79 aim:127 fixFirstPoint:195 applyFirstFix:202 commitSnap:216 previewWillBeGrip:244 idleForRecording:249 cancelDraw:257 abandonShape:266 …(+4)

## drawing/tools
- **ArcDrawTool** (248) — Yay çizimi · [ArcDrawTool:11] trackSweep:9 onTouch:26 cancel:81 drawPreview:87 resetPreview:178
- **EllipseDrawTool** (140) — Elips çizimi (iki karşılıklı köşe) · [EllipseDrawTool:11] onTouch:13 cancel:50 drawPreview:56 resetPreview:91
- **IDrawTool** (52) — Çizim aracı arayüzü · [IDrawTool:11] 
- **LineDrawTool** (135) — Çizgi çizimi · [LineDrawTool:8] onTouch:11 cancel:51 drawPreview:57 resetPreview:88
- **PointDrawTool** (76) — Nokta · [PointDrawTool:7] onTouch:6 cancel:26 drawPreview:31 resetPreview:41
- **PolygonDrawTool** (216) — Çokgen · [PolygonDrawTool:16] setSides:14 deletePreviewEdges:21 onTouch:26 cancel:64 drawPreview:70 resetPreview:148
- **PolylineDrawTool** (243) — Çoklu çizgi · [PolylineDrawTool:12] onTouch:11 cancel:88 onSceneReplaced:98 drawPreview:107 resetPreview:155
- **RectDrawTool** (155) — Dikdörtgen · [RectDrawTool:8] deletePreview:14 onTouch:21 cancel:64 drawPreview:70 resetPreview:109
- **RingDrawTool** (156) — Daire (merkez + yarıçap) · [RingDrawTool:9] onTouch:12 cancel:45 drawPreview:51 resetPreview:103

## editing
- **ArrayTool** (540) — Dizi (kapalı profil / açık zincir, tek çözüm) · [ArrayTool:10] arrayGrips:13 isProfileShape:25 endPosition:31 partSize:36 createCopy:44 closedProfile:69 hasTangentBetween:97 connectedChain:105 profileParts:139 isArrayMember:204 linkArcEndsToNeighbourArrays:222 snapStepToNeighbourArray:277 …(+3)
- **ChamferTool** (219) — Pah · [ChamferTool:8] chamferAt:14
- **CornerArtifacts** (411) — Sanal köşe + pah/yuvarlat artefaktları · [CornerArtifacts:17] findFilletArc:9 findFilletArcsForLine:19 findChamferLinesForLine:29 findChamferLine:46 chamferDisplay:64 findVirtualCornersForLine:101 gapCornerMovesWeldedEnd:118 preserveVirtualCorner:148
- **ExtendTool** (342) — Uzat · [ExtendTool:9] sceneReach:10 releaseConstraintsForEndpointMove:34 boundaryAsLine:143 boundaryAsCircle:148 lineCircleNearest:154 acceptIfClose:169 refineExtendPointOnLine:174 refineExtendPointOnCircle:190 extendAt:209
- **FilletTool** (609) — Yuvarlat · [FilletTool:8] describe:50 closestOnCarrier:74 generateLoci:94 intersectLoci:106 wrap2Pi:140 keptSideIsUsable:143 cyclicToArc:172 removedGripFor:217 trimToTangentPoint:234 filletGeneric:296 filletAt:438
- **IntersectionManager** (224) — Kesişim noktası kayıtları · [IntersectionManager:9] addIntersection:10 deleteRecordPoints:98 removeIntersectionsOf:128 removeRecordsContaining:141 clearIntersectionPointsOf:163 recalcIntersectionsOf:170
- **MirrorTool** (329) — Aynala · [MirrorTool:10] linkMirrorCopy:23 isJoinable:44 mirroredEnd:50 partSpan:55 mirrorPartnerOf:63 tangentBetween:71 dropLineEndSymmetry:78 closeMirrorJoints:85 closeAxisJoints:118 discardShape:149 buildReflect:164 mirrorAt:196 …(+2)
- **OffsetTool** (509) — Öteleme · [OffsetTool:8] tailGrip:40 headGrip:41 isChainShape:43 neighborAt:46 gripPos:61 travelTangent:69 offsetEnd:96 setLineEnd:112 setArcEnd:117 carrierOf:126 intersectCarriers:138 wrapTwoPi:164 …(+2)
- **RotateTool** (340) — Döndür · [RotateTool:8] polarGrips:17 linkToPivot:35 linkPolar:59 rotatedCopy:112 rotateAt:148
- **ScaleTool** (177) — Ölçekle · [ScaleTool:8] scaleAt:12 scaleProfileInPlace:60
- **TrimTool** (646) — Kırp · [TrimTool:10] trimWrap2Pi:10 trimParamOf:16 collectEndpointGripsAt:36 collectJoinCluster:57 pointLiesOnShape:83 mirroredAbout:110 addSymmetryLike:127 transferSymmetryToOppositeEnds:139 addCutEndSymmetry:170 compute:202 goneSpan:282 trimAt:289

## input
- **InputHandler** (411) — Dokunma / jest durumu · [PendingUpdate:12 InputHandler:19] handlePan:14 handleZoom:46 handleMove:76 beginDrag:187 beginSelectedDrag:278 cancel:287

## primitives
- **Arc** (643) — Yay şekli · [Basic_Arc:12 Arc:62] isAngleInArc:13 buildVertices:79 initGPU:94 setupGPU:135 clearGPU:140 draw:145 hitTest:165 updateGeometry:201 setupGPU:285 clearGPU:294 draw:304 hitTest:313 …(+10)
- **Ellipse** (342) — Elips şekli (eksen kilitleri; kısıt desteği yok) · [Basic_Ellipse:15 Ellipse:34] buildVertices:26 initGPU:43 setupGPU:64 clearGPU:66 draw:70 hitTest:91 updateGeometry:107 setupGPU:152 clearGPU:159 draw:166 hitTest:174 updateFromGrip:206 …(+4)
- **Line** (381) — Çizgi şekli · [Basic_Line:11 Line:27] initGPU:23 clearGPU:63 setupGPU:68 draw:73 updateGeometry:82 hitTest:113 setupGPU:169 clearGPU:175 draw:182 updateGrip:188 hitTest:206 updateFromGrip:240 …(+4)
- **Point** (237) — Nokta şekli · [Basic_Point:13 Point:30] initGPU:21 setupGPU:51 clearGPU:56 draw:61 updatePosition:75 hitTest:91 setupGPU:124 clearGPU:128 draw:133 hitTest:137 updateFromGrip:145 toJson:154 …(+3)
- **Ring** (321) — Daire (halka) şekli (`radius` public, merkez getCenterX/Y) · [Basic_Ring:12 Ring:30] buildVertices:27 initGPU:42 setupGPU:69 clearGPU:74 draw:79 hitTest:98 updateGeometry:116 setupGPU:159 clearGPU:164 draw:170 hitTest:175 updateFromGrip:199 …(+5)
- **Shape** (224) — BasicShape + Shape temel sınıfları, ShapeType enum · [ShapeType:16 ShapeCategory:32 IntersectionData:34 DrawShape:45 Action:56 …(+3)] 

## rendering
- **AimRenderer** (83) — Artının ve kaldırınca seçilecek şeyin (sarı) çizimi · [AimRenderer:6] line:5 square:9 cross:14 draw:20 target:31
- **AxisAndGridRenderer** (183) — X/Y eksenleri, orijin, ızgara · [AxisAndGridRenderer:8] setup:8 draw:62 drawGrid:97
- **ConstraintHitTester** (698) — Kısıt ikonu konumu + hit-test (TEK kaynak) · [ConstraintHitTester:7] gripWorldXY:20 gripWorldXYf:59 constraintCircleOf:66 constraintTangentPoint:73 expandBoundsWithDimensions:109 constraintDimensionSegment:129 constraintAngleWedge:229 angleWedgeRadius:334 angleDisplayValueDeg:338 constraintIconAnchor:358 constraintDistanceEndpoints:474 isChamferOwnAngle:501 …(+7)
- **ConstraintRenderer** (480) — Kısıt ikonları / ölçü çizimi · [ConstraintRenderer:7] refersToHidden:15 groupRefersToHidden:19 drawConstraints:24 drawCoincidentIcon:386 drawHVIcon:402 drawTangentIcon:426 drawPointOnShapeIcon:442
- **DimensionLabelLayout** (360) — Ölçü etiketi otomatik yerleşimi · [DimensionLabelLayout:29] isLabeled:16 candidatesFor:32 overlapArea:89 pointInBox:97 segmentHitsBox:102 circleHitsBox:118 sampledCurveHitsBox:129 geometryHitsBox:148 boundsOf:178 labelBox:215 assignIconSlots:229 layout:252
- **Text7SegmentRenderer** (232) — 7-segment sayı çizimi · [Text7SegmentRenderer:7] drawTempLines:20 drawDigit:65 advanceFor:143 drawString:149 formatNumber:164 drawNumber:179 textWidth:186

## snap
- **SnapManager** (310) — Nokta snap + açı (45° ±5°) snap · [SnapManager:7] apply:4 applyImpl:15 computeGridSpacing:220

## storage
- **DxfExporter** (96) — DXF (R12 ASCII) dışa aktarma: çizgi/yay/daire/nokta, elips çokluçizgi; yardımcı geometri ve ölçüler hariç · num:9 pair:14 pair:15 deg:16 toDxf:23
- **HistoryManager** (85) — Geri al / ileri al yığınları · [HistoryState:10 HistoryBatch:25 HistoryManager:33] pushState:6 undo:16 redo:26 reset:36
- **JsonSerializer** (568) — save() / loadShapes() / validate() (dış dosya denetimi) · [JsonSerializer:8] masterCategoryToString:15 stringToMasterCategory:24 shapeTypeToString:31 stringToShapeType:45 save:57 loadShapes:195 validate:411
- **SessionRecorder** (398) — Oturum kaydı: sahneyi değiştiren JNI çağrıları dosyaya; ~8 MB'ta güvenli karede döndürür (session.part1.ssrec, parça başlığı durum taşır) (masaüstü oynatıcı: tests/solver_test/test_replay.cpp) · writeLine:26 writeState:35 writeHeader:104 rotate:130 setPath:143 setRotateBytes:148 rotateBytes:149 partIndex:150 setFingers:151 partPath:152 enabled:159 path:160 …(+9)
- **ShapeRepository** (1415) — create_*, findShapeAt, silme, temizleme, hit-test · [SelectedPart:17 ShapeRepository:24] create_point:16 create_line:24 create_arc:35 create_ring:49 create_rect:59 create_polygon:80 create_ellipse:148 reloadGPU:160 isDerivedIntersectionPoint:181 hasAnyConstraintReferencing:189 promoteDerivedPoint:199 applyUserPointColor:259 hitPriorityRank:273 hitDistance:301 shapeAt:330 findShapeAt:393 nearerBody:427 nearestGripOf:437 gripsAtSamePoint:457 applySnapConstraints:482 bodyDistance:548 findShapeNearestBody:598 handOverRelations:626 isArraySpine:733 isAngleBetweenGuides:771 isPolarSpoke:776 addDanglingSpines:788 deleteSelected:870 selectInBox:963 selectedPart:993 selectWholeShape:1014 translateOneShape:1044 translateSelectedBy:1081 translateSubgraphBy:1117 translateOneShapeBy:1125 toggleConstructionSelected:1129 clearAllSelections:1143 clearSelectionsExcept:1149 formatShapeInfo:1156 formatGripInfo:1194 …(+3)

## utils
- **CanvasTheme** (42) — Tuval zemini rengi, açık zeminde renk koyulaştırma sınırı (vertex.glsl uMaxLuminance), ızgara rengi · [Rgb:12] 
- **DisplayFormat** (49) — Sayı gösterimi (ölçü biçimleri, niceRoundDown)
- **Geometry** (550) — Kesişim / geometri yardımcıları · [IntersectPoint:8 SceneBounds:14 Geometry:19] wrap360:10 tangencyTolerance:32 tangentCornerTolerance:37 clampTOnSegment:52 lineCircleTangentT:63 circleCircleTangentPoint:80 isPointOnArc:101 intersectLineLine:135 intersectLineArc:159 intersectArcArc:208 intersectLineRing:256 intersectRingRing:292 …(+5)
- **Lang** (26) — (görev tanımsız — tools/codemap_roles.txt'e ekle) · [Language:13] 
- **Utils** (118) — Shader yükleme, GL hata denetimi · [Utils:20] checkGlError:8 checkCompileErrors:14 loadShaderProgram:33 readShaderFromAssets:56

## java/com/ms/simplesketch
(Kotlin)
- **AppLanguage** (48) — (görev tanımsız — tools/codemap_roles.txt'e ekle) · uiCode:25 syncNative:28 showPicker:30
- **BugReport** (388) — Hata raporu: süreç başında çökme denetimi (session.alive + ApplicationExitInfo → session.prev.ssrec), ≡ → Hata Bildir (MARK + zip + FileProvider paylaşım); SimpleSketchApp · onCreate:31 recordingFile:85 prevRecordingFile:86 recordingPartFile:87 prevPartFile:88 onProcessStart:90 onActivityStarted:94 onActivityStopped:97 onActivityCreated:101 onActivityResumed:102 onActivityPaused:103 onActivitySaveInstanceState:104 onActivityDestroyed:105 writeAliveMarker:109 …(+12)
- **CanvasBackground** (38) — Çizim zemini paleti (12 renk) ve kayıtlı seçim · current:30 save:35
- **DrawnSizeBar** (85) — Az önce çizilen şeklin ölçü şeridi: sayıya dokununca değer diyaloğu · update:30 sizeField:40 render:44 newField:64 text:65
- **EditPopup** (72) — Boş tuvale basılı tutunca açılan menü: Geri Al, İleri Al, Seçileni Sil · show:19 px:22 button:31 refresh:49
- **FingerAim** (119) — Parmak modu: artı parmağın üstünde, nokta kalkışta; uç sürüklerken yukarı süzülme · down:38 move:45 up:53 remember:66 steadyPoint:76 abort:83 begin:89 startLift:99 endLift:100 lift:104 isFinger:117
- **FirstDrawingTutorial** (124) — "Deneyerek öğren" adımları: dikdörtgen + ölçü · touchTarget:21 tick:27 rectangleArmed:73 askRectangleTool:75 askSize:80 askLength:87 readScene:99 shortNumber:116
- **GestureGuide** (336) — "Hareketler": animasyonlu hareket kartları (koddan çizilir) · show:35 dp:39 getItemCount:55 onCreateViewHolder:56 onBindViewHolder:71 showPage:92 onScrollStateChanged:100 draw:118 ramp:167 lerp:171 onDraw:173 grid:194 draw:199 drawAimed:209 …(+8)
- **IconHelp** (207) — Araç açıklamaları: uzun basma baloncuğu + üstteki ipucu satırı · styled:126 textFor:134 attachAll:146 dismiss:163 show:169 dp:173
- **LessonTutorial** (196) — Tek aracın alıştırmasını çalıştırır (Tutorial alt sınıfı) · stepLabel:16 tick:21 readScene:92 nextTap:96 checkRelease:99 touchTarget:112 tapSpots:139 nearest:142 aims:145 strokes:146 aimTarget:148 screen:161 label:163 showResult:166 …(+4)
- **Lessons** (303) — Araç alıştırmalarının içeriği: hazır sahne, dokunuş sırası, bitti koşulu (çizim, kısıtlamalar, ölçüler, düzenleme) · shape:32 all:33 has:34 indexOf:35 aimed:51 LessonScene:255 JSONObject:256 JSONObject:257 JSONObject:259 angle:260 polar:263 line:268 ring:270 scene:272 …(+10)
- **LessonsActivity** (112) — Bir grubun alıştırma listesi, öğrenildi işaretleri · px:28 onCreate:30 onResume:38 params:63 row:66 open:68 leave:70 intent:77 practiceRow:82 px:84
- **MainActivity** (2224) — Ana UI: alt bar şeritleri, dokunma, diyaloglar, proje açma/temizleme, kısıt listesi paneli · run:132 onCreate:257 strip:336 panelOpen:342 panelButton:343 shapeButton:351 toolButton:357 startPractice:358 closeViewCard:370 closeEditPopup:371 allowDelete:373 allowMove:375 showConstraintsAs:380 collect:384 worldToScreen:393 gridCorner:394 exitTool:395 allowSizeBar:396 sizeField:397 finishTutorial:398 leaveForPractice:403 leaveTutorial:415 onSaveInstanceState:423 onConfigurationChanged:432 pushUiStateToNative:441 onPause:453 onResume:466 setupGLSurface:479 setupBottomBarLayout:502 isRulerEnabled:532 applyViewSettings:534 showConstraintsAs:557 refreshConstraintViewButtons:564 cycleConstraintView:573 showRuler:578 hintsEnabled:593 setHintsEnabled:595 updateToolHint:600 applyPanelLayout:612 setupModeButtons:642 setupEditButtons:681 setupShapeButtons:756 onConstructionButton:788 setConstructionMode:799 showPolygonSidesDialog:808 setupConstraintButtons:848 setupViewCard:920 showViewCard:976 addViewRow:990 addViewToggle:1015 addConstraintButton:1021 addPanelButton:1028 setupDimensionButtons:1051 setupMenuButton:1083 showHelpMenu:1133 valueDialogOpen:1158 startSelectAim:1169 showNothingToSelect:1182 dragSelection:1196 setupSelectionButtons:1202 aimsWith:1226 exitIfMissed:1234 setupTouchHandler:1238 checkConstraintWarning:1427 afterValueDialogApplied:1439 colorCoordinates:1454 paint:1455 checkSelectedShapeInfo:1464 checkPendingDimensionRequest:1481 valueOrExact:1503 …(+44)
- **NativeLib** (223) — JNI bildirimleri + MyGLRenderer · onFrameNeeded:26 loadProject:52 loadPracticeScene:54 onSurfaceCreated:177 onSurfaceChanged:195 onDrawFrame:203 onScale:212 onScaleBegin:217 onScaleEnd:221
- **Practice** (40) — Öğrenme yolunun sırası (3 rehber + 35 ders), öğrenildi kaydı, sıradaki kart · isLearned:16 markLearned:17 intent:19 byName:24 after:25 firstUnlearned:26 learnedCount:27 prefs:30 learned:31
- **ProjectManager** (140) — Proje/dosya işlemleri (SAF, autoSave) · saveToUri:35 readTextFromUri:54 loadFromUri:73 loadAutosave:83 autoSave:96 getTrackedUris:128 addTrackedUri:130 removeTrackedUri:132 getUriDisplayName:134
- **ProjectPickerActivity** (416) — Açılış ekranı (Yeni Çizim, kayıtlı projeler, taslak kartı) · onCreate:63 setupLearnCard:94 refreshLearnCard:110 onResume:115 setupDraftCard:129 refreshDraftCard:144 resumeDraft:153 onNewDrawingClicked:158 showDraftMenu:176 showDeleteDraftDialog:184 onSaveInstanceState:199 onRestoreInstanceState:207 refreshProjectList:214 startDrawing:222 …(+15)
- **ProjectStore** (292) — Proje deposu (liste, küçük resim, meta) · trackedUris:40 add:45 remove:49 replace:54 write:62 prefs:66 info:76 query:93 fileNameFromUri:125 displayName:128 treeDocumentUriFor:145 renameChangesUri:170 parentFolderUri:175 rename:191 …(+10)
- **RulerView** (205) — Kenar cetveli (üst X, sol Y) + eksen adları X / Y (yalnız gösterge, görünüm native getRulerView) · setLightCanvas:49 pick:50 worldToScreen:81 gridCorner:85 corner:88 update:93 onDraw:102 drawAxisNames:126 drawAxis:140 subdivisions:195 format:201
- **SelectTutorial** (131) — "Seç, taşı, sil" rehberi: basılı tutup Seç, taşıma okları, çöp kutusu, gizlenen kısıtlar · tick:21 selectAgain:74 touchTarget:79 aimTarget:92 near:95 onRing:98 rim:103 readRings:105
- **SelectionButtons** (121) — Seçilenin yanındaki taşı tutamağı ve çöp kutusu: yerleşim, sürükleme · update:73 relayout:84 place:86 show:96 spot:103 x:110 y:111 fits:115
- **SettingsActivity** (152) — ☰ → Ayarlar ekranı (Görünüm: çizim zemini, cetvel, ızgara) · onCreate:26 bindSwitch:55 bindChoice:62 dp:64 addTiles:100 showSelected:130
- **SketchDialogs** (224) — Tek diyalog / açılır menü stili (koyu blueprint, gece/gündüz bağımsız): builder, popupMenu, EditText/CheckBox/etiket renkleri, tehlikeli düğme · builder:41 showHelp:48 px:52 option:56 showAbout:91 showLicenses:136 asset:140 licenseText:161 popupMenu:192 label:195 styleEditText:202 styleCheckBox:213 markDanger:221
- **ToolStrip** (70) — Kayan araç şeridi (≥56dp slotlar) · onMeasure:41
- **ToolsTutorial** (157) — "Yardımcı araçlar" alıştırması: cetvel, ızgara, snap, ortho, basılı tutup geri alma ve silme · straight:17 touches:18 tick:31 showLine:87 askHold:92 ready:98 at:117 target:120 onGrid:121 roomAround:124 clearance:128 segmentDistance:136 readLines:143
- **Tutorial** (447) — Rehberlerin ortak altyapısı: görev kartı, ✓ geçişi, hedef halkası/parmak katmanı · panelOpen:45 panelButton:46 toolButton:54 shapeButton:56 startPractice:57 closeViewCard:67 closeEditPopup:68 allowDelete:71 allowMove:74 showConstraintsAs:81 worldToScreen:85 gridCorner:86 exitTool:87 allowSizeBar:89 …(+21)
- **ViewSettings** (46) — Kalıcı cetvel / ızgara / çizim biçimi / kısıt görünümü ayarı; Ayarlar ekranı ve Görünüm kartı ortak kullanır · prefs:14 ruler:16 setRuler:17 grid:20 setGrid:21 fingerMode:24 setFingerMode:25 sizeBar:28 setSizeBar:29 constraintView:32 setConstraintView:34
- **WelcomeActivity** (148) — İlk açılış ekranı: bu sürümün yenilikleri + öğrenme yolu; açılış ekranındaki "Öğrenmeye devam et" kartının durumu · px:31 onCreate:33 onResume:42 addNews:69 addPath:74 heading:86 text:91 params:95 open:99 leave:101 prefs:132 seen:133 markSeen:134 mustFinish:135 …(+7)

## Testler (tests/solver_test/)
Çalıştırma: `cd tests/solver_test && ./build_and_run.sh` · ASan `./build_and_run_asan.sh` · tek test `./test_solver --only test_adi`. Test eklemek: ilgili konu dosyasında işlevi yaz + `RUN(test_adi);` kaydı.
- **gl_stub.cpp** (35 satır)
- **main.cpp** (171 satır)
- **test_constraints.cpp** (2036 satır, 70 test) — örnek: test_horizontal_vertical test_grip_pin_category test_near_tangent_line_arc_joint_warns_when_unsolvable test_save_load_roundtrip_point_on_shape test_independent_points_may_both_pin_to_origin 
- **test_copy_tools.cpp** (3364 satır, 98 test) — örnek: test_equal_radius_pair_unaffected_by_array_of_one_member test_lug_plate_mirror_and_outward_offset test_mirror_ring test_array_ring test_equal_length_pair_unaffected_by_array_of_one_member 
- **test_dimensions_angles.cpp** (2939 satır, 92 test) — örnek: test_parallel_equal_length test_angle_line_line test_triangle_two_45_angles_then_origin_pin test_fully_constrained_flags test_large_dimension_edit_steps_to_solution 
- **test_drag_solver.cpp** (1212 satır, 30 test) — örnek: test_kitchen_sink_with_new_constraint_types test_shrink_preference_does_not_block_legitimate_growth test_rejected_drag_frame_changes_nothing test_kitchen_sink_everything_together test_drag_guard_does_not_block_underconstrained_shapes 
- **test_draw_primitives.cpp** (905 satır, 31 test) — örnek: test_polygon_triangle_edge_body_drag_smooth test_polygon_rejects_tiny_radius test_ellipse_center_follows_coincident_line_endpoint test_translate_selected_by_moves_only_selected_shapes test_polygon_can_be_dragged_by_its_edge 
- **test_dxf.cpp** (389 satır, 7 test) — örnek: test_dxf_export_geometry_exact test_dxf_export_arc_drawn_clockwise test_dxf_export_ellipse_chord_tolerance test_dxf_roundtrip_all_constraint_types test_dxf_roundtrip_large_coordinates 
- **test_fillet_chamfer.cpp** (2336 satır, 73 test) — örnek: test_fillet_keeps_corner_dimensions_on_virtual_corner test_fillet_gapped_lines_variants test_copy_tools_work_on_chamfer_line test_without_the_radius_dimension_the_fillet_arcs_balloon test_chamfer_display_on_obtuse_corner 
- **test_fuzz_ui.cpp** (1586 satır, 16 test) — örnek: test_fuzz_ui_0 test_fuzz_ui_3 test_fuzz_ui_6 test_meta_ui_1 test_meta_ui_4 
- **test_mechanisms.cpp** (10121 satır, 58 test) — örnek: test_four_bar_linkage_drag_full_turn test_peaucellier_linkage_drag test_klann_leg_drag test_swing_arm_roller_cam_drag test_parallel_ruler_two_stage_drag 
- **test_misc.cpp** (901 satır, 25 test) — örnek: test_deleting_shape_cleans_up_new_constraint_types test_load_can_resolve_constraints_once_on_open test_constraint_list_set_all_hidden test_ordinary_tangency_icon_still_shows test_whole_shape_constraint_picks_the_body_under_the_finger 
- **test_part_drawings.cpp** (1099 satır, 21 test) — örnek: test_flange_plate_builds_fully_constrained test_curved_slot_internal_tangents test_tension_arm_fixed_point_line_circle_intersection test_fully_constrained_hexagon_does_not_budge_when_dragged test_undimensioned_tilted_slot_rejected_before_radii_vanish 
- **test_plateau.cpp** (222 satır, 3 test) — örnek: test_plateau_analysis test_radius_plateau_seed4_is_polished test_fixed_point_lever_seed63_is_polished 
- **test_rail_profile.cpp** (365 satır, 13 test) — örnek: test_angled_joint_slides_along_rail_without_flipping test_point_on_shape_fixed_point_free_rail_accepted test_rail_profile_builds_closed_and_dimensioned test_rail_profile_joint_slides_along_rail test_anchored_rail_profile_height_is_still_a_free_dof 
- **test_replay.cpp** (528 satır, 4 test) — örnek: test_replay_roundtrip test_replay_mark test_replay_rotation test_replay_file 
- **test_selection_snap.cpp** (1922 satır, 61 test) — örnek: test_intersection_exactly_at_segment_endpoint_not_dropped test_arc_tool_snap_auto_constraints test_grid_snap_disabled_leaves_position_untouched test_promoted_point_survives_recalc_without_dangling test_rejected_constraint_still_leaves_point_promoted 
- **test_symmetry.cpp** (542 satır, 19 test) — örnek: test_pcd_flange_point_on_circle_symmetry test_symmetric_closed_profile_holds_all_joints test_symmetric_line_ends_about_x_axis test_symmetric_free_axis_is_itself_a_degree_of_freedom test_symmetric_duplicate_rejected_in_both_orders 
- **test_trim_extend.cpp** (1606 satır, 58 test) — örnek: test_slot_trim_produces_two_lines_and_two_arcs test_trim_arc test_two_trimmed_circles_move_together test_extend_preserves_other_end_coincidence test_extend_works_on_array_copy 
- **test_ui_modes.cpp** (2606 satır, 76 test) — örnek: test_ui_draw_line_rect_circle test_ui_length_and_distance_dialogs test_ui_width_keeps_undimensioned_height test_fuzz_found_rejected_distance_restores_joint_side test_meta_found_seed21_tangent_icon_at_arc_start 
- **dxf_roundtrip.h** (446 satır)
- **proto_two_layer.h** (240 satır)
- **test_common.h** (1050 satır)
- **ui_session.h** (252 satır)

## Diğer
- `CONTEXT.md` (kısa çekirdek) · `docs/` (arşiv: history, drawings, emulator-recipe) · `tools/` (gen_codemap.sh, split_context.py) · `app/src/main/assets/shaders/` (GLSL)
