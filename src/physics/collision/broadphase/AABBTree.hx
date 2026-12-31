package physics.collision.broadphase;

import physics.collision.broadphase.Broadphase.IBroadphase;

#if heaps
private class DebugVisitor extends TreeVisitor {
	public var root : h3d.scene.Object;
	var rand : hxd.Rand;

	public inline function new() {
		root = new h3d.scene.Object();
		rand = new hxd.Rand(0);
	}

	public inline function init() {
		root.removeChildren();
	}

	inline function toBounds( aabb : AABB ) {
		var bounds = new h3d.col.Bounds();
		bounds.xMax = aabb.max.x;
		bounds.yMax = aabb.max.y;
		bounds.zMax = aabb.max.z;
		bounds.xMin = aabb.min.x;
		bounds.yMin = aabb.min.y;
		bounds.zMin = aabb.min.z;
		return bounds;
	}

	public inline function visitNode( node : TreeNode ) {
		visitBody(node);
		return true;
	}

	public inline function visitBody( body : TreeNode ) {
		rand.init(body.height);
		var color = new h3d.Vector(rand.rand(),rand.rand(),rand.rand());
		root.addChild(new h3d.scene.Box(color.toColor(), toBounds(body.aabb), true));
		return true;
	}
}
#end

class AABBTree implements IBroadphase {
	var nodes : StaticArray<TreeNode>;
	var rootID : Int;
	var freeID : Int;
	var allocatedNodeCount : Int;
	var nodeCount : Int;
	var aabbInflate : Scalar;
	public var grid2d(default, null) : Grid2d;

	public function new( aabbInflate : Scalar, initSize : Int = 16 ) {
		this.aabbInflate = aabbInflate;
		init(initSize);
	}

	function init( initSize : Int ) {
		if( initSize < 1 )
			initSize = 1;
		rootID = TreeNode.NULL_TREE_NODE;
		nodeCount = 0;
		allocatedNodeCount = initSize;

		nodes = new StaticArray(TreeNode, allocatedNodeCount);

		// Initialize the allocated nodes
		for (i in 0...allocatedNodeCount) {
			var n = nodes.pushEmpty();
			n.nextID = i + 1;
			n.height = -1;
		}

		var lastNode = nodes.get(allocatedNodeCount - 1);
		lastNode.nextID = TreeNode.NULL_TREE_NODE;
		lastNode.height = -1;
		freeID = 0;
		grid2d?.clear();
	}

	public function reset( initSize : Int = 16 ) {
		init(initSize);
	}

	public function enableGrid2d( cellSize : Float ) {
		grid2d = new Grid2d(cellSize);
		for( i in 0...allocatedNodeCount ) {
			var n = nodes.get(i);
			if( n.isLeaf() )
				grid2d.add(n.aabb);
		}
	}

	public inline function addBody(aabb : AABB, id : BodyID ) : Int {
		var nodeID = addObjectInternal(aabb);

		var node = nodes.get(nodeID);
		node.bodyID = id;

		return nodeID;
	}

	function allocNode() : Int {
		if ( freeID == TreeNode.NULL_TREE_NODE ) {
			Assert.t( nodeCount == allocatedNodeCount );

			allocatedNodeCount *= 2;
			nodes.resize(allocatedNodeCount);

			for ( i in nodeCount...allocatedNodeCount ) {
				var n = nodes.pushEmpty();
				n.nextID = i + 1;
				n.height = -1;
			}
			var lastNode = nodes.get(allocatedNodeCount - 1);
			lastNode.nextID = TreeNode.NULL_TREE_NODE;
			lastNode.height = -1;
			freeID = nodeCount;
		}

		var id = freeID;
		var node = nodes.get(id);
		freeID = node.nextID;
		node.nextID = TreeNode.NULL_TREE_NODE;
		node.height = 0;
		nodeCount++;

		return id;
	}

	function releaseNode(nodeID : Int) {
		Assert.t(nodeCount > 0);
		Assert.t(nodeID >= 0 && nodeID < allocatedNodeCount);
		Assert.t(nodes.get(nodeID).height >= 0);
		var node = nodes.get(nodeID);
		node.nextID = freeID;
		node.height = -1;
		freeID = nodeID;
		nodeCount--;
	}

	inline function addObjectInternal( aabb : AABB ) : Int {
		var nodeID = allocNode();
		Assert.t(nodeID >= 0);

		var gap = aabb.getExtent() * aabbInflate * 0.5;
		var node = nodes.get(nodeID);
		node.aabb.min.load(aabb.min - gap);
		node.aabb.max.load(aabb.max + gap);
		grid2d?.add(node.aabb);

		node.height = 0;

		insertLeafNode(nodeID);
		Assert.t(nodes.get(nodeID).isLeaf());

		return nodeID;
	}

	function reserve( count : Int ) {
		if( allocatedNodeCount - nodeCount >= count )
			return;
		var oldCount = allocatedNodeCount;
		allocatedNodeCount = Math.imax(allocatedNodeCount * 2, nodeCount + count);
		nodes.resize(allocatedNodeCount);
		for( i in oldCount...allocatedNodeCount ) {
			var n = nodes.pushEmpty();
			n.nextID = i + 1;
			n.height = -1;
		}
		nodes.get(allocatedNodeCount - 1).nextID = freeID;
		freeID = oldCount;
	}

	public function addBodies( aabbs : Array<AABB>, ids : Array<BodyID>, outNodes : Array<Int> ) {
		var count = aabbs.length;
		outNodes.resize(count);
		if( count == 0 )
			return;
		reserve(count * 2 - 1);
		var order = new hl.Bytes(count * 4);
		var centers = new hl.Bytes(count * 12);
		for( i in 0...count ) {
			var b = aabbs[i];
			order.setI32(i * 4, i);
			centers.setF32(i * 12, (b.min.x + b.max.x) * 0.5);
			centers.setF32(i * 12 + 4, (b.min.y + b.max.y) * 0.5);
			centers.setF32(i * 12 + 8, (b.min.z + b.max.z) * 0.5);
		}
		var root = buildGroup(order, centers, 0, count, aabbs, ids, outNodes);
		insertSubTree(root);
	}

	function buildGroup( order : hl.Bytes, centers : hl.Bytes, start : Int, end : Int, aabbs : Array<AABB>, ids : Array<BodyID>, outNodes : Array<Int> ) : Int {
		if( end - start == 1 ) {
			var i = order.getI32(start * 4);
			var id = allocNode();
			var node = nodes.get(id);
			var aabb = aabbs[i];
			var gap = aabb.getExtent() * aabbInflate * 0.5;
			node.aabb.min.load(aabb.min - gap);
			node.aabb.max.load(aabb.max + gap);
			grid2d?.add(node.aabb);
			node.bodyID = ids[i];
			outNodes[i] = id;
			return id;
		}

		var parentID = allocNode();

		var minX = Math.SCALAR_MAX, minY = Math.SCALAR_MAX, minZ = Math.SCALAR_MAX;
		var maxX = -Math.SCALAR_MAX, maxY = -Math.SCALAR_MAX, maxZ = -Math.SCALAR_MAX;
		for( i in start...end ) {
			var c = order.getI32(i * 4) * 12;
			var x : Scalar = centers.getF32(c), y : Scalar = centers.getF32(c + 4), z : Scalar = centers.getF32(c + 8);
			if( x < minX ) minX = x;
			if( x > maxX ) maxX = x;
			if( y < minY ) minY = y;
			if( y > maxY ) maxY = y;
			if( z < minZ ) minZ = z;
			if( z > maxZ ) maxZ = z;
		}
		var ex = maxX - minX, ey = maxY - minY, ez = maxZ - minZ;
		var axis = ex >= ey && ex >= ez ? 0 : (ey >= ez ? 1 : 2);

		var mid = (start + end) >> 1;
		inline function key( i : Int ) : Scalar return centers.getF32(order.getI32(i * 4) * 12 + axis * 4);
		var lo = start, hi = end - 1;
		while( lo < hi ) {
			var pivot = key((lo + hi) >> 1);
			var i = lo, j = hi;
			while( i <= j ) {
				while( key(i) < pivot ) i++;
				while( key(j) > pivot ) j--;
				if( i <= j ) {
					var t = order.getI32(i * 4);
					order.setI32(i * 4, order.getI32(j * 4));
					order.setI32(j * 4, t);
					i++;
					j--;
				}
			}
			if( mid <= j )
				hi = j;
			else if( mid >= i )
				lo = i;
			else
				break;
		}

		var leftID = buildGroup(order, centers, start, mid, aabbs, ids, outNodes);
		var rightID = buildGroup(order, centers, mid, end, aabbs, ids, outNodes);
		var parent = nodes.get(parentID);
		var left = nodes.get(leftID);
		var right = nodes.get(rightID);
		parent.leftChild = leftID;
		parent.rightChild = rightID;
		parent.aabb.mergeTwo(left.aabb, right.aabb);
		parent.height = Math.imax(left.height, right.height) + 1;
		left.nextID = parentID;
		right.nextID = parentID;
		return parentID;
	}

	public function removeBody( nodeID : Int ) {
		Assert.t(nodeID >= 0 && nodeID < allocatedNodeCount);
		Assert.t(nodes.get(nodeID).isLeaf());
		grid2d?.remove(nodes.get(nodeID).aabb);
		removeLeafNode(nodeID);
		releaseNode(nodeID);
	}

	public inline function updateBody( nodeID : Int, aabb : AABB, forceReinsert : Bool ) {
		Assert.t(nodeID >= 0 && nodeID < allocatedNodeCount);
		Assert.t(nodes.get(nodeID).isLeaf());
		Assert.t(nodes.get(nodeID).height >= 0);

		if ( !forceReinsert && nodes.get(nodeID).aabb.containsAABB(aabb) )
			return false;

		removeLeafNode(nodeID);

		var node = nodes.get(nodeID);
		grid2d?.remove(node.aabb);
		node.aabb = aabb;
		var gap = aabb.getExtent() * aabbInflate * 0.5;
		node.aabb.min.load(aabb.min - gap);
		node.aabb.max.load(aabb.max + gap);
		grid2d?.add(node.aabb);

		Assert.t(nodes.get(nodeID).aabb.containsAABB(aabb));

		insertLeafNode(nodeID);

		return true;
	}

	/**
		Build entire tree at once, `bodyID` of each leaf is its index in `bounds`.
	**/
	public function build( bounds : StaticArray<AABB> ) : Void {
		Assert.t(nodeCount == 0);
		var n = bounds.length;
		if ( n == 0 ) {
			rootID = TreeNode.NULL_TREE_NODE;
			return;
		}
		var centroids = new Array<Scalar>();
		for ( i in 0...n ) {
			var c = bounds.get(i).getCenter();
			centroids.push(c.x);
			centroids.push(c.y);
			centroids.push(c.z);
		}
		var order = [for ( i in 0...n ) i];
		rootID = buildRange(bounds, centroids, order, 0, n);
	}

	function buildRange( bounds : StaticArray<AABB>, centroids : Array<Scalar>, order : Array<Int>, begin : Int, end : Int ) : Int {
		if ( end - begin == 1 ) {
			var idx = order[begin];
			var nodeID = allocNode();
			var node = nodes.get(nodeID);
			node.aabb = bounds.get(idx);
			node.bodyID = idx;
			return nodeID;
		}

		var meanX = 0.0, meanY = 0.0, meanZ = 0.0;
		for ( i in begin...end ) {
			var c = order[i] * 3;
			meanX += centroids[c];
			meanY += centroids[c + 1];
			meanZ += centroids[c + 2];
		}
		var inv = 1.0 / (end - begin);
		meanX *= inv;
		meanY *= inv;
		meanZ *= inv;

		var devX = 0.0, devY = 0.0, devZ = 0.0;
		for ( i in begin...end ) {
			var c = order[i] * 3;
			var dx = centroids[c] - meanX;
			var dy = centroids[c + 1] - meanY;
			var dz = centroids[c + 2] - meanZ;
			devX += dx * dx;
			devY += dy * dy;
			devZ += dz * dz;
		}
		var axis = devX > devY ? (devZ > devX ? 2 : 0) : (devZ > devY ? 2 : 1);
		var splitValue = axis == 0 ? meanX : (axis == 1 ? meanY : meanZ);

		var left = begin;
		var right = end;
		while ( left < right ) {
			while ( left < right && centroids[order[left] * 3 + axis] < splitValue )
				left++;
			while ( left < right && centroids[order[right - 1] * 3 + axis] >= splitValue )
				right--;
			if ( left < right ) {
				right--;
				var tmp = order[left];
				order[left] = order[right];
				order[right] = tmp;
				left++;
			}
		}
		Assert.t(left == right);

		var mid = left;
		if ( mid == begin || mid == end ) {
			var half = (end - begin) >> 1;
			Assert.t(half > 0);
			mid = begin + half;
		}

		var leftID = buildRange(bounds, centroids, order, begin, mid);
		var rightID = buildRange(bounds, centroids, order, mid, end);

		var nodeID = allocNode();
		var node = nodes.get(nodeID);
		var leftNode = nodes.get(leftID);
		var rightNode = nodes.get(rightID);
		node.leftChild = leftID;
		node.rightChild = rightID;
		node.aabb.mergeTwo(leftNode.aabb, rightNode.aabb);
		node.height = 1 + (leftNode.height > rightNode.height ? leftNode.height : rightNode.height);
		leftNode.nextID = nodeID;
		rightNode.nextID = nodeID;

		return nodeID;
	}

	function insertLeafNode(nodeID : Int) {
		if ( rootID == TreeNode.NULL_TREE_NODE ) {
			rootID = nodeID;
			nodes.get(rootID).nextID = TreeNode.NULL_TREE_NODE;
			return;
		}

		Assert.t(rootID != TreeNode.NULL_TREE_NODE);

		var node = nodes.get(nodeID);
		var newNodeAABB = node.aabb.clone();
		var curID = rootID;
		while( !nodes.get(curID).isLeaf() ) {
			var curNode = nodes.get(curID);
			var leftChild = curNode.leftChild;
			var rightChild = curNode.rightChild;

			var volumeAABB = curNode.aabb.getVolume();
			var mergedAABBs = new AABB(new Vec3(), new Vec3());
			mergedAABBs.mergeTwo(curNode.aabb, newNodeAABB);
			var mergeVolume = mergedAABBs.getVolume();

			var costS = 2.0 * mergeVolume;
			var costI = 2.0 * (mergeVolume - volumeAABB);

			var costLeft : Scalar;
			var leftNode = nodes.get(leftChild);
			var currentAndLeftAABB = new AABB(new Vec3(), new Vec3());
			currentAndLeftAABB.mergeTwo(newNodeAABB, leftNode.aabb);
			if( leftNode.isLeaf() ) {
				costLeft = currentAndLeftAABB.getVolume() + costI;
			} else {
				var leftChildVolume = leftNode.aabb.getVolume();
				costLeft = costI + currentAndLeftAABB.getVolume() - leftChildVolume;
			}

			var costRight : Scalar;
			var rightNode = nodes.get(rightChild);
			var currentAndRightAABB = new AABB(new Vec3(), new Vec3());
			currentAndRightAABB.mergeTwo(newNodeAABB, rightNode.aabb);
			if ( rightNode.isLeaf() ) {
				costRight = currentAndRightAABB.getVolume() + costI;
			} else {
				var rightChildVolume = rightNode.aabb.getVolume();
				costRight = costI + currentAndRightAABB.getVolume() - rightChildVolume;
			}

			if ( costS < costLeft && costS < costRight )
				break;

			curID = costLeft < costRight ? leftChild : rightChild;
		}

		var siblingNodeID = curID;

		var newParentNodeID = allocNode();
		var newParentNode = nodes.get(newParentNodeID);

		var siblingNode = nodes.get(siblingNodeID);
		var oldParentNodeID = siblingNode.nextID;

		// We must reget node since allocNode may have realloc the array of nodes
		node = nodes.get(nodeID);

		newParentNode.nextID = oldParentNodeID;
		newParentNode.aabb.mergeTwo(siblingNode.aabb, newNodeAABB);
		newParentNode.height = siblingNode.height + 1;
		Assert.t(newParentNode.height > 0);

		if ( oldParentNodeID != TreeNode.NULL_TREE_NODE ) {
			var oldParentNode = nodes.get(oldParentNodeID);
			Assert.t(!oldParentNode.isLeaf());
			if ( oldParentNode.leftChild == siblingNodeID )
				oldParentNode.leftChild = newParentNodeID;
			else
				oldParentNode.rightChild = newParentNodeID;
			newParentNode.leftChild = siblingNodeID;
			newParentNode.rightChild = nodeID;
			siblingNode.nextID = newParentNodeID;
			node.nextID = newParentNodeID;
		} else {
			newParentNode.leftChild = siblingNodeID;
			newParentNode.rightChild = nodeID;
			siblingNode.nextID = newParentNodeID;
			node.nextID = newParentNodeID;
			rootID = newParentNodeID;
		}
		curID = node.nextID;
		Assert.t(!nodes.get(curID).isLeaf());
		while ( curID != TreeNode.NULL_TREE_NODE ) {
			curID = balanceSubTreeAtNode(curID);
			var curNode = nodes.get(curID);
			Assert.t(nodes.get(nodeID).isLeaf());
			Assert.t(!nodes.get(curID).isLeaf());
			var leftChild = curNode.leftChild;
			var rightChild = curNode.rightChild;
			Assert.t(leftChild != TreeNode.NULL_TREE_NODE);
			Assert.t(rightChild != TreeNode.NULL_TREE_NODE);

			curNode.height = Math.imax(nodes.get(leftChild).height, nodes.get(rightChild).height) + 1;

			Assert.t( curNode.height > 0 );

			curNode.aabb.mergeTwo(nodes.get(leftChild).aabb, nodes.get(rightChild).aabb);
			curID = nodes.get(curID).nextID;
		}

		Assert.t(nodes.get(nodeID).isLeaf());
	}

	function insertSubTree( nodeID : Int ) {
		if( rootID == TreeNode.NULL_TREE_NODE ) {
			rootID = nodeID;
			nodes.get(rootID).nextID = TreeNode.NULL_TREE_NODE;
			return;
		}

		var newNodeAABB = nodes.get(nodeID).aabb.clone();
		var curID = rootID;
		while( !nodes.get(curID).isLeaf() ) {
			var curNode = nodes.get(curID);
			var leftChild = curNode.leftChild;
			var rightChild = curNode.rightChild;

			var volumeAABB = curNode.aabb.getVolume();
			var mergedAABBs = new AABB(new Vec3(), new Vec3());
			mergedAABBs.mergeTwo(curNode.aabb, newNodeAABB);
			var mergeVolume = mergedAABBs.getVolume();

			var costS = 2.0 * mergeVolume;
			var costI = 2.0 * (mergeVolume - volumeAABB);

			var costLeft : Scalar;
			var leftNode = nodes.get(leftChild);
			var currentAndLeftAABB = new AABB(new Vec3(), new Vec3());
			currentAndLeftAABB.mergeTwo(newNodeAABB, leftNode.aabb);
			if( leftNode.isLeaf() )
				costLeft = currentAndLeftAABB.getVolume() + costI;
			else
				costLeft = costI + currentAndLeftAABB.getVolume() - leftNode.aabb.getVolume();

			var costRight : Scalar;
			var rightNode = nodes.get(rightChild);
			var currentAndRightAABB = new AABB(new Vec3(), new Vec3());
			currentAndRightAABB.mergeTwo(newNodeAABB, rightNode.aabb);
			if( rightNode.isLeaf() )
				costRight = currentAndRightAABB.getVolume() + costI;
			else
				costRight = costI + currentAndRightAABB.getVolume() - rightNode.aabb.getVolume();

			if( costS < costLeft && costS < costRight )
				break;

			curID = costLeft < costRight ? leftChild : rightChild;
		}

		var siblingNodeID = curID;
		var newParentNodeID = allocNode();
		var newParentNode = nodes.get(newParentNodeID);
		var siblingNode = nodes.get(siblingNodeID);
		var node = nodes.get(nodeID);
		var oldParentNodeID = siblingNode.nextID;

		newParentNode.nextID = oldParentNodeID;
		newParentNode.leftChild = siblingNodeID;
		newParentNode.rightChild = nodeID;
		siblingNode.nextID = newParentNodeID;
		node.nextID = newParentNodeID;
		if( oldParentNodeID != TreeNode.NULL_TREE_NODE ) {
			var oldParentNode = nodes.get(oldParentNodeID);
			if( oldParentNode.leftChild == siblingNodeID )
				oldParentNode.leftChild = newParentNodeID;
			else
				oldParentNode.rightChild = newParentNodeID;
		} else
			rootID = newParentNodeID;

		curID = newParentNodeID;
		while( curID != TreeNode.NULL_TREE_NODE ) {
			refreshNode(curID);
			curID = rebalanceSubTree(curID);
			curID = nodes.get(curID).nextID;
		}
	}

	inline function refreshNode( nodeID : Int ) {
		var node = nodes.get(nodeID);
		var left = nodes.get(node.leftChild);
		var right = nodes.get(node.rightChild);
		node.height = Math.imax(left.height, right.height) + 1;
		node.aabb.mergeTwo(left.aabb, right.aabb);
	}

	/**
		Unlike a single `balanceSubTreeAtNode`, also fixes imbalances greater than 2, such as
		the one left by inserting a whole subtree. Heights below `nodeID` must be up to date.
	**/
	function rebalanceSubTree( nodeID : Int ) : Int {
		while( true ) {
			var topID = balanceSubTreeAtNode(nodeID);
			if( topID == nodeID )
				return nodeID;
			rebalanceSubTree(nodeID);
			refreshNode(topID);
			nodeID = topID;
		}
	}

	function removeLeafNode( nodeID : Int ) {
		Assert.t(nodeID >= 0 && nodeID < allocatedNodeCount);
		Assert.t(nodes.get(nodeID).isLeaf());

		if ( rootID == nodeID ) {
			rootID = TreeNode.NULL_TREE_NODE;
			return;
		}

		var node = nodes.get(nodeID);
		var parentID = node.nextID;
		var parentNode = nodes.get(parentID);
		var grandParentNodeID = parentNode.nextID;
		var siblingNodeID = parentNode.leftChild == nodeID ? parentNode.rightChild : parentNode.leftChild;
		var siblingNode = nodes.get(siblingNodeID);

		if ( grandParentNodeID != TreeNode.NULL_TREE_NODE ) {
			var grandParentNode = nodes.get(grandParentNodeID);
			if ( grandParentNode.leftChild == parentID )
				grandParentNode.leftChild = siblingNodeID;
			else {
				Assert.t( grandParentNode.rightChild == parentID );
				grandParentNode.rightChild = siblingNodeID;
			}

			siblingNode.nextID = grandParentNodeID;
			releaseNode(parentID);

			var curID = grandParentNodeID;
			while ( curID != TreeNode.NULL_TREE_NODE ) {
				curID = balanceSubTreeAtNode(curID);

				Assert.t(!nodes.get(curID).isLeaf());

				var curNode = nodes.get(curID);
				var leftChild = curNode.leftChild;
				var rightChild = curNode.rightChild;

				var leftNode = nodes.get(leftChild);
				var rightNode = nodes.get(rightChild);
				curNode.aabb.mergeTwo(leftNode.aabb, rightNode.aabb);
				curNode.height = Math.imax(leftNode.height, rightNode.height) + 1;
				Assert.t(curNode.height > 0);

				curID = nodes.get(curID).nextID;
			}
		} else {
			rootID = siblingNodeID;
			siblingNode.nextID = TreeNode.NULL_TREE_NODE;
			releaseNode(parentID);
		}
	}

	function balanceSubTreeAtNode( nodeID : Int ) : Int {
		Assert.t(nodeID != TreeNode.NULL_TREE_NODE);

		var nodeA = nodes.get(nodeID);

		if ( nodeA.isLeaf() || nodeA.height < 2 )
			return nodeID;

		var nodeBID = nodeA.leftChild;
		var nodeCID = nodeA.rightChild;

		inline function assertID(nodeID : Int) { Assert.t(nodeID >= 0 || nodeID < allocatedNodeCount); }
		assertID(nodeBID);
		assertID(nodeCID);

		var nodeB = nodes.get(nodeBID);
		var nodeC = nodes.get(nodeCID);

		var balanceFactor = nodeC.height - nodeB.height;

		if ( balanceFactor > 1 ) {
			Assert.t( !nodeC.isLeaf() );

			var nodeFID = nodeC.leftChild;
			var nodeGID = nodeC.rightChild;
			assertID(nodeFID);
			assertID(nodeGID);
			var nodeF = nodes.get(nodeFID);
			var nodeG = nodes.get(nodeGID);

			nodeC.leftChild = nodeID;
			nodeC.nextID = nodeA.nextID;
			nodeA.nextID = nodeCID;

			if( nodeC.nextID != TreeNode.NULL_TREE_NODE ) {

				if ( nodes.get(nodeC.nextID).leftChild == nodeID )
					nodes.get(nodeC.nextID).leftChild = nodeCID;
				else {
					Assert.t( nodes.get(nodeC.nextID).rightChild == nodeID );
					nodes.get(nodeC.nextID).rightChild = nodeCID;
				}
			} else
				rootID = nodeCID;

			Assert.t(!nodeC.isLeaf());
			Assert.t(!nodeA.isLeaf());

			if ( nodeF.height > nodeG.height ) {

				nodeC.rightChild = nodeFID;
				nodeA.rightChild = nodeGID;
				nodeG.nextID = nodeID;

				nodeA.aabb.mergeTwo(nodeB.aabb, nodeG.aabb);
				nodeC.aabb.mergeTwo(nodeA.aabb, nodeF.aabb);

				nodeA.height = Math.imax(nodeB.height, nodeG.height) + 1;
				nodeC.height = Math.imax(nodeA.height, nodeF.height) + 1;
				Assert.t(nodeA.height > 0);
				Assert.t(nodeC.height > 0);
			} else {

				nodeC.rightChild = nodeGID;
				nodeA.rightChild = nodeFID;
				nodeF.nextID = nodeID;

				nodeA.aabb.mergeTwo(nodeB.aabb, nodeF.aabb);
				nodeC.aabb.mergeTwo(nodeA.aabb, nodeG.aabb);

				nodeA.height = Math.imax(nodeB.height, nodeF.height) + 1;
				nodeC.height = Math.imax(nodeA.height, nodeG.height) + 1;
				Assert.t(nodeA.height > 0);
				Assert.t(nodeC.height > 0);
			}

			return nodeCID;
		}

		if ( balanceFactor < -1 ) {
			Assert.t(!nodeB.isLeaf());

			var nodeFID = nodeB.leftChild;
			var nodeGID = nodeB.rightChild;
			assertID(nodeFID);
			assertID(nodeGID);
			var nodeF = nodes.get(nodeFID);
			var nodeG = nodes.get(nodeGID);

			nodeB.leftChild = nodeID;
			nodeB.nextID = nodeA.nextID;
			nodeA.nextID = nodeBID;

			if ( nodeB.nextID != TreeNode.NULL_TREE_NODE ) {
				if( nodes.get(nodeB.nextID).leftChild == nodeID )
					nodes.get(nodeB.nextID).leftChild = nodeBID;
				else {
					Assert.t(nodes.get(nodeB.nextID).rightChild == nodeID);
					nodes.get(nodeB.nextID).rightChild = nodeBID;
				}
			} else {
				rootID = nodeBID;
			}

			Assert.t(!nodeB.isLeaf());
			Assert.t(!nodeA.isLeaf());

			if(nodeF.height > nodeG.height) {
				nodeB.rightChild = nodeFID;
				nodeA.leftChild = nodeGID;
				nodeG.nextID = nodeID;

				nodeA.aabb.mergeTwo(nodeC.aabb, nodeG.aabb);
				nodeB.aabb.mergeTwo(nodeA.aabb, nodeF.aabb);

				nodeA.height = Math.imax(nodeC.height, nodeG.height) + 1;
				nodeB.height = Math.imax(nodeA.height, nodeF.height) + 1;
				Assert.t(nodeA.height > 0);
				Assert.t(nodeB.height > 0);
			} else {
				nodeB.rightChild = nodeGID;
				nodeA.leftChild = nodeFID;
				nodeF.nextID = nodeID;

				nodeA.aabb.mergeTwo(nodeC.aabb, nodeF.aabb);
				nodeB.aabb.mergeTwo(nodeA.aabb, nodeG.aabb);

				nodeA.height = Math.imax(nodeC.height, nodeF.height) + 1;
				nodeB.height = Math.imax(nodeA.height, nodeG.height) + 1;
				Assert.t(nodeA.height > 0);
				Assert.t(nodeB.height > 0);
			}

			return nodeBID;
		}

		return nodeID;
	}

	public function getTreeNode( nodeID : Int ) : TreeNode {
		return nodes.get(nodeID);
	}

	@:generic
	public function walkTree<T : TreeVisitor>( visitor : T ) : Void {
		if ( nodeCount == 0 )
			return;
		if ( visitor.inUse )
			throw "Can't use already in-use Visitor!";
		visitor.inUse = true;
		var stack = visitor.stack;
		if ( stack == null || stack.length < nodeCount ) {
			stack = new hl.NativeArray<Int>(nodeCount);
			visitor.stack = stack;
		}

		stack[0] = rootID;
		var cursor = 1;
		while ( cursor > 0 ) {
			var id = stack[--cursor];
			if ( id == TreeNode.NULL_TREE_NODE )
				continue;

			var nodeToVisit = nodes.get(id);

			if ( nodeToVisit.isLeaf() ) {
				if ( !visitor.visitBody(nodeToVisit) )
					break;
			} else if ( visitor.visitNode(nodeToVisit) ) {
				stack[cursor++] = nodeToVisit.leftChild;
				stack[cursor++] = nodeToVisit.rightChild;
			}
		}
		visitor.inUse = false;
	}

	#if heaps
	var debugVisitor : DebugVisitor;
	public function makeDebugObj() : h3d.scene.Object {
		if( debugVisitor == null )
			debugVisitor = new DebugVisitor();
		debugVisitor.init();
		walkTree(debugVisitor);
		return debugVisitor.root;
	}
	#end
}