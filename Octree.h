#ifndef Octree_H
#define Octree_H

#include <cstddef>
#include <vector>
#include "OctreePoint.h"

namespace brandonpelfrey {

	/**!
	 *
	 */
	class Octree {
		// Physical position/size. This implicitly defines the bounding 
		// box of this node
		Vec3 origin;         //! The physical center of this node
		Vec3 halfDimension;  //! Half the width/height/depth of this node

		// The tree has up to eight children and can additionally store
		// a point, though in many applications only, the leaves will store data.
		Octree *children;    //! Contiguous array of 8 child octants (NULL if leaf)
		OctreePoint *data;   //! Data point to be stored at a node

		/*
				Children follow a predictable pattern to make accesses simple.
				Here, - means less than 'origin' in that dimension, + means greater than.
				child:	0 1 2 3 4 5 6 7
				x:      - - - - + + + +
				y:      - - + + - - + +
				z:      - + - + - + - +
		 */

		Octree()
			: children(NULL), data(NULL) {
			}

		public:
		Octree(const Vec3& origin, const Vec3& halfDimension) 
			: origin(origin), halfDimension(halfDimension), children(NULL), data(NULL) {
			}

		Octree(const Octree& copy)
			: origin(copy.origin), halfDimension(copy.halfDimension), children(NULL), data(copy.data) {

			}

		~Octree() {
			// Recursively destroy octants
			delete[] children;
		}

		// Determine which octant of the tree would contain 'point'
		int getOctantContainingPoint(const Vec3& point) const {
			return ((point.x >= origin.x) << 2) |
			       ((point.y >= origin.y) << 1) |
			       (point.z >= origin.z);
		}

		bool isLeafNode() const {
			// We are a leaf iff we have no children.
			return children == NULL;
		}

		void insert(OctreePoint* point) {
			const Vec3& pos = point->getPosition();
			Octree *node = this;

			for (;;) {
				// Descend through interior nodes iteratively
				while (node->children != NULL) {
					node = &node->children[node->getOctantContainingPoint(pos)];
				}

				// If this leaf doesn't have a data point yet, store it and finish
				if (node->data == NULL) {
					node->data = point;
					return;
				}

				// Split this leaf into 8 contiguous child octants and re-insert both points
				OctreePoint *oldPoint = node->data;
				node->data = NULL;

				Octree *kids = new Octree[8];
				const Vec3 childHalf = node->halfDimension * .5f;
				const float ox = node->origin.x;
				const float oy = node->origin.y;
				const float oz = node->origin.z;
				const float hx = childHalf.x;
				const float hy = childHalf.y;
				const float hz = childHalf.z;

				kids[0].origin = Vec3(ox - hx, oy - hy, oz - hz); kids[0].halfDimension = childHalf;
				kids[1].origin = Vec3(ox - hx, oy - hy, oz + hz); kids[1].halfDimension = childHalf;
				kids[2].origin = Vec3(ox - hx, oy + hy, oz - hz); kids[2].halfDimension = childHalf;
				kids[3].origin = Vec3(ox - hx, oy + hy, oz + hz); kids[3].halfDimension = childHalf;
				kids[4].origin = Vec3(ox + hx, oy - hy, oz - hz); kids[4].halfDimension = childHalf;
				kids[5].origin = Vec3(ox + hx, oy - hy, oz + hz); kids[5].halfDimension = childHalf;
				kids[6].origin = Vec3(ox + hx, oy + hy, oz - hz); kids[6].halfDimension = childHalf;
				kids[7].origin = Vec3(ox + hx, oy + hy, oz + hz); kids[7].halfDimension = childHalf;
				node->children = kids;

				const int oldOct = node->getOctantContainingPoint(oldPoint->getPosition());
				const int newOct = node->getOctantContainingPoint(pos);
				if (oldOct != newOct) {
					kids[oldOct].data = oldPoint;
					kids[newOct].data = point;
					return;
				}

				// Both points fell into the same child; keep splitting iteratively
				node = &kids[oldOct];
				node->data = oldPoint;
			}
		}

		// This is a really simple routine for querying the tree for points
		// within a bounding box defined by min/max points (bmin, bmax)
		// All results are pushed into 'results'
		void getPointsInsideBox(const Vec3& bmin, const Vec3& bmax, std::vector<OctreePoint*>& results) {
			// If we're at a leaf node, just see if the current data point is inside
			// the query bounding box
			if (children == NULL) {
				if (data != NULL) {
					const Vec3& p = data->getPosition();
					if (p.x > bmax.x || p.y > bmax.y || p.z > bmax.z) return;
					if (p.x < bmin.x || p.y < bmin.y || p.z < bmin.z) return;
					results.push_back(data);
				}
				return;
			}

			// Interior node: inspect each of the 8 contiguous child octants in order
			Octree * const kids = children;
			for (int i = 0; i < 8; ++i) {
				Octree& child = kids[i];

				// Empty leaf cannot contain any points
				if (child.children == NULL && child.data == NULL) continue;

				// Compute the min/max corners of this child octant
				const Vec3 cmax = child.origin + child.halfDimension;
				if (cmax.x < bmin.x || cmax.y < bmin.y || cmax.z < bmin.z) continue;
				const Vec3 cmin = child.origin - child.halfDimension;
				if (cmin.x > bmax.x || cmin.y > bmax.y || cmin.z > bmax.z) continue;

				if (child.children == NULL) {
					const Vec3& p = child.data->getPosition();
					if (p.x > bmax.x || p.y > bmax.y || p.z > bmax.z) continue;
					if (p.x < bmin.x || p.y < bmin.y || p.z < bmin.z) continue;
					results.push_back(child.data);
				} else {
					child.getPointsInsideBox(bmin, bmax, results);
				}
			}
		}

	};

}
#endif
