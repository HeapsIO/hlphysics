package physics.collision.broadphase;

typedef Broadphase = #if (physics_broadphase == "grid2d") AABBGrid2D #elseif (physics_broadphase == "grid2dz") AABBGrid2DZ #else AABBTree #end;

interface IBroadphase {
	var grid2d(default, null) : Grid2d;
	function addBody( aabb : AABB, id : BodyID ) : Int;
	function addBodies( aabbs : Array<AABB>, ids : Array<BodyID>, outNodes : Array<Int> ) : Void;
	function removeBody( nodeID : Int ) : Void;
	function updateBody( nodeID : Int, aabb : AABB, forceReinsert : Bool ) : Bool;
	function getTreeNode( nodeID : Int ) : TreeNode;
	function enableGrid2d( cellSize : Float ) : Void;
	function reset( initSize : Int = 16 ) : Void;
	#if heaps
	function makeDebugObj() : h3d.scene.Object;
	#end
}
